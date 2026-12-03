"""
agent: the AI that lets you control the arm by chatting.

You type "put the egg in the tray, gently" and Claude (Anthropic's model)
works out the steps, calling the robot's skills as TOOLS:

    look_at_table -> sees the camera image + measured objects
    pick_up(object_id, grip_force_n) -> chooses the force from what the object is
    place_in_tray / place_on_table / move_gripper / open_gripper / grip / go_home / get_status

The loop (one "turn" of the chat):
    1. send the conversation + tool list to Claude (streamed, so text appears live)
    2. if Claude asks for tools, run them on the robot, send the results back
    3. repeat until Claude answers without asking for a tool

Needs an Anthropic API key, from (first match wins):
  1. ANTHROPIC_API_KEY in the environment
  2. ~/.config/yoru_arm/anthropic_api_key, written when you paste a key into
     Yoru Arm's chat panel with "Remember on this computer" ticked
     (only your user can read it; it is outside the project, so never on GitHub)
  3. a key pasted without "remember" (kept in memory until the next restart)
"""

from __future__ import annotations

import json
import os
import threading
import time
from typing import Callable, Optional

import anthropic

from arm_control.skills import Cancelled, RobotSkills

MODEL = "claude-opus-5-5"
KEY_FILE = os.path.expanduser("~/.config/yoru_arm/anthropic_api_key")

SYSTEM_PROMPT = """You are Yoru Arm's assistant: you control a real-time simulated robot arm through tools. You're chatting with its owner in a small chat panel, so keep replies short and friendly (a sentence or two, plain language, no headings).

The robot: a 6-joint arm on a table, with a two-finger parallel gripper (opens to 80 mm; can grasp things up to 74 mm wide). Each finger pad has a flex sensor that measures how hard it presses (newtons). A depth camera on the wrist looks where the gripper points. There is a tray at the back-left of the table (x=0.08, y=0.36, 24 cm square, room for four things) for putting things in.

Coordinates: metres from the robot's base, x = forwards, y = to the robot's left, z = up from the table top. Gripper orientation roll/pitch/yaw is in degrees; 0,0,0 = pointing straight down.

How to work:
- Before picking anything, call look_at_table to see what's there and get object numbers. Look again after objects may have moved (after placing something, a failed grasp, or if your last look is old).
- Identify each object from the camera image plus the measurements (size, height, colour). Glass looks see-through/grey and shiny; an egg is a small cream oval; a sponge is a soft yellow/green block; a soda can is a cylinder about 66 mm wide and 115 mm tall.
- Choose the grip force from what the object is, before squeezing:
  * very fragile (egg, glass, light bulb, thin plastic cup): 1.5-3 N
  * soft or squishy (sponge, fruit, bread): 2-4 N
  * light and sturdy (wooden or plastic block, small box): 5-8 N
  * heavier rigid things (full can, bottle, tool): 8-15 N
  Never use more than you need; a too-hard grip can break things. 20 N is the hardware limit.
- After pick_up, check the flex readings and object width it reports. If it says something broke or slipped, tell the user honestly.
- Only do what the user asked. If a request is ambiguous (e.g. two similar objects), ask which one. If something can't be done (too wide, out of reach), say so and suggest an alternative.
- The user can press Stop at any moment; if a tool says it was stopped, stop and wait for instructions."""


def _tool(name, description, properties=None, required=None):
    return {
        "name": name,
        "description": description,
        "strict": True,
        "eager_input_streaming": True,
        "input_schema": {
            "type": "object",
            "properties": properties or {},
            "required": required or [],
            "additionalProperties": False,
        },
    }


TOOLS = [
    _tool("look_at_table",
          "Move the arm above the table, take a picture with the wrist camera and detect objects. Returns the "
          "annotated image (numbered boxes) and, for each object: id, position x/y (m), height (m), length and "
          "width of its footprint (m), colour, whether it is round, and whether it was only partly in view."),
    _tool("pick_up",
          "Pick up object #object_id from the latest look_at_table, gripping with grip_force_n newtons per finger "
          "(choose by fragility: 1.5-3 fragile, 2-4 soft, 5-8 sturdy, 8-15 heavy). Closes gently until both flex "
          "sensors feel contact, then holds that force and lifts. Reports measured forces and object width.",
          {"object_id": {"type": "integer", "description": "Object number from look_at_table"},
           "grip_force_n": {"type": "number", "description": "Squeeze per finger in newtons, 0.5-20"}},
          ["object_id", "grip_force_n"]),
    _tool("place_in_tray", "Put the held object down in the tray (each call uses a free spot)."),
    _tool("place_on_table", "Put the held object down on the table at x, y (metres from the robot base).",
          {"x": {"type": "number"}, "y": {"type": "number"}}, ["x", "y"]),
    _tool("move_gripper",
          "Move the gripper to a position (m) and orientation (degrees; 0,0,0 = pointing down). z must be >= 0.02.",
          {k: {"type": "number"} for k in ("x", "y", "z", "roll", "pitch", "yaw")},
          ["x", "y", "z", "roll", "pitch", "yaw"]),
    _tool("open_gripper", "Open the fingers to width_mm between the pads (0-80). Releases anything held.",
          {"width_mm": {"type": "number"}}, ["width_mm"]),
    _tool("grip", "Close the fingers where they are and hold force_n newtons per finger (0.5-20).",
          {"force_n": {"type": "number"}}, ["force_n"]),
    _tool("go_home", "Move the arm back to its home pose."),
    _tool("get_status", "Current gripper pose, flex sensor forces, what is held, known objects, broken objects."),
]

# What to show in the chat while each tool runs
TOOL_LABELS = {
    "look_at_table": "Looking at the table",
    "pick_up": "Picking up #{object_id} with {grip_force_n} N",
    "place_in_tray": "Putting it in the tray",
    "place_on_table": "Putting it down at ({x}, {y})",
    "move_gripper": "Moving to ({x}, {y}, {z})",
    "open_gripper": "Opening the gripper to {width_mm} mm",
    "grip": "Gripping with {force_n} N",
    "go_home": "Going home",
    "get_status": "Checking sensors",
}


def _validate(name: str, args) -> Optional[str]:
    """Eager input streaming means the API doesn't validate tool inputs for us."""
    spec = next((t for t in TOOLS if t["name"] == name), None)
    if spec is None:
        return f"unknown tool {name}"
    if not isinstance(args, dict):
        return "input is not an object"
    props = spec["input_schema"]["properties"]
    for key in spec["input_schema"]["required"]:
        if key not in args:
            return f"missing {key}"
    for key, value in args.items():
        if key not in props:
            return f"unexpected {key}"
        want = props[key]["type"]
        if want == "integer" and not (isinstance(value, int) and not isinstance(value, bool)):
            return f"{key} must be an integer"
        if want == "number" and (isinstance(value, bool) or not isinstance(value, (int, float))):
            return f"{key} must be a number"
    return None


class ArmAgent:
    def __init__(self, skills: RobotSkills, emit: Callable[[dict], None], effort: str = "medium"):
        self.skills = skills
        self.emit = emit  # sends an event to the chat UI
        self.effort = effort
        self.messages: list = []
        self.busy = False
        self._stop = threading.Event()
        self._client: Optional[anthropic.Anthropic] = None
        self._api_key, self.key_source = None, None
        if os.environ.get("ANTHROPIC_API_KEY"):
            self._api_key, self.key_source = os.environ["ANTHROPIC_API_KEY"], "environment"
        else:
            saved = self._read_saved_key()
            if saved:
                self._api_key, self.key_source = saved, "saved"

    # ------------------------------------------------------------- setup
    @staticmethod
    def _read_saved_key() -> Optional[str]:
        try:
            with open(KEY_FILE) as f:
                return f.read().strip() or None
        except OSError:
            return None

    def set_api_key(self, key: str, remember: bool = False):
        """Use this key now; with remember=True also save it for next time (readable only by you)."""
        self._api_key = key.strip() or None
        self._client = None
        self.key_source = "session"
        if remember and self._api_key:
            os.makedirs(os.path.dirname(KEY_FILE), mode=0o700, exist_ok=True)
            fd = os.open(KEY_FILE, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
            with os.fdopen(fd, "w") as f:
                f.write(self._api_key + "\n")
            os.chmod(KEY_FILE, 0o600)  # in case the file already existed with looser permissions
            self.key_source = "saved"

    def forget_api_key(self):
        """Delete the saved key and stop using it (an ANTHROPIC_API_KEY variable still applies)."""
        try:
            os.remove(KEY_FILE)
        except FileNotFoundError:
            pass
        self._client = None
        if os.environ.get("ANTHROPIC_API_KEY"):
            self._api_key, self.key_source = os.environ["ANTHROPIC_API_KEY"], "environment"
        else:
            self._api_key, self.key_source = None, None

    def has_credentials(self) -> bool:
        return bool(self._api_key or os.environ.get("ANTHROPIC_AUTH_TOKEN")
                    or os.path.isdir(os.path.expanduser("~/.config/anthropic")))

    def client(self) -> anthropic.Anthropic:
        if self._client is None:
            # Ask for gzip only: Ubuntu 22.04's system `brotli` (1.0.9) is too old for the SDK's
            # HTTP layer, and a brotli-compressed reply would crash while being read.
            headers = {"Accept-Encoding": "gzip, deflate"}
            self._client = (anthropic.Anthropic(api_key=self._api_key, default_headers=headers) if self._api_key
                            else anthropic.Anthropic(default_headers=headers))
        return self._client

    def reset(self):
        self.messages = []

    def stop(self):
        self._stop.set()
        self.skills.cancel()

    # ------------------------------------------------------------- tools
    def _run_tool(self, name: str, args: dict):
        s = self.skills
        if name == "look_at_table":
            r = s.look()
            image = r.pop("image_b64", None)
            if image:
                self.emit({"type": "image", "b64": image})
            content = [{"type": "text", "text": json.dumps(r)}]
            if image:
                content.insert(0, {"type": "image", "source": {"type": "base64", "media_type": "image/jpeg", "data": image}})
            return r, content
        r = {
            "pick_up": lambda: s.pick(args["object_id"], args["grip_force_n"]),
            "place_in_tray": s.place_in_tray,
            "place_on_table": lambda: s.place_on_table(args["x"], args["y"]),
            "move_gripper": lambda: s.move_to(args["x"], args["y"], args["z"], args["roll"], args["pitch"], args["yaw"]),
            "open_gripper": lambda: s.open_gripper(args["width_mm"]),
            "grip": lambda: s.grip(args["force_n"]),
            "go_home": s.home,
            "get_status": s.status,
        }[name]()
        return r, json.dumps(r)

    # ------------------------------------------------------------- one chat turn
    def run(self, user_text: str):
        """Handle one user message (blocking; call from a worker thread)."""
        self.busy = True
        self._stop.clear()
        before = len(self.messages)  # to undo a turn the API never answered
        if not self.has_credentials():
            self.emit({"type": "error", "text": "No API key yet. Click the key icon at the top of this panel and paste "
                                                 "an Anthropic API key (or start the simulation with ANTHROPIC_API_KEY set)."})
            self.busy = False
            self.emit({"type": "done"})
            return
        self.messages.append({"role": "user", "content": user_text})
        try:
            self._loop()
        except Cancelled:
            self.emit({"type": "status", "text": "Stopped."})
        except anthropic.AuthenticationError:
            self.emit({"type": "error", "text": "The API key was rejected. Paste a valid Anthropic API key in the chat settings."})
            del self.messages[before:]
        except anthropic.PermissionDeniedError:
            self.emit({"type": "error", "text": "This API key isn't allowed to use the model."})
            del self.messages[before:]
        except anthropic.RateLimitError:
            self.emit({"type": "error", "text": "Rate limited by the API. Wait a moment and try again."})
            del self.messages[before:]
        except anthropic.APIConnectionError:
            self.emit({"type": "error", "text": "Can't reach the Anthropic API. Check the internet connection."})
            del self.messages[before:]
        except anthropic.APIStatusError as e:
            if "credit balance" in str(e.message).lower():
                text = ("Your Anthropic account has no credit yet, so I can't think. Add some at "
                        "console.anthropic.com > Settings > Billing (a few dollars lasts a long time), then ask again.")
            else:
                text = f"API error {e.status_code}: {e.message}"
            self.emit({"type": "error", "text": text})
            del self.messages[before:]
        except anthropic.AnthropicError as e:
            self.emit({"type": "error", "text": str(e)})
            del self.messages[before:]
        except Exception as e:  # never let the chat die silently
            self.emit({"type": "error", "text": f"Something went wrong: {type(e).__name__}: {e}"})
            del self.messages[before:]
        finally:
            self.busy = False
            self.emit({"type": "done"})

    def _loop(self):
        json_retries = 0
        while True:
            if self._stop.is_set():
                raise Cancelled()
            self.emit({"type": "status", "text": "Thinking..."})
            try:
                with self.client().beta.messages.stream(
                    model=MODEL,
                    max_tokens=16000,
                    system=SYSTEM_PROMPT,
                    tools=TOOLS,
                    messages=self.messages,
                    thinking={"type": "adaptive"},
                    output_config={"effort": self.effort},
                    cache_control={"type": "ephemeral"},
                    betas=["server-side-fallback-2026-07-01"],
                    fallbacks="default",
                ) as stream:
                    for event in stream:
                        if self._stop.is_set():
                            break
                        if event.type == "text":
                            self.emit({"type": "text", "text": event.text})
                        elif event.type == "content_block_start" and event.content_block.type == "tool_use":
                            self.emit({"type": "status", "text": "Planning a move..."})
                    if self._stop.is_set():
                        raise Cancelled()
                    response = stream.get_final_message()
                json_retries = 0
            except ValueError:
                # tool input JSON the SDK couldn't parse at all: re-ask (bounded)
                json_retries += 1
                if json_retries > 2:
                    raise
                continue

            self.messages.append({"role": "assistant", "content": response.content})
            if response.stop_reason == "pause_turn":
                continue
            if response.stop_reason == "refusal":
                self.emit({"type": "error", "text": "Claude declined that request."})
                return
            tool_uses = [b for b in response.content if b.type == "tool_use"]
            if not tool_uses:
                return
            if response.stop_reason == "max_tokens":
                self.emit({"type": "error", "text": "The reply was cut off; please ask again."})
                return

            results = []
            for block in tool_uses:
                if self._stop.is_set():
                    break
                args = block.input
                problem = _validate(block.name, args)
                if problem:
                    results.append({"type": "tool_result", "tool_use_id": block.id, "is_error": True,
                                    "content": json.dumps({"INVALID_JSON": json.dumps(args), "problem": problem})})
                    continue
                label = TOOL_LABELS.get(block.name, block.name).format(**args)
                self.emit({"type": "tool", "id": block.id, "name": block.name, "label": label, "input": args})
                t0 = time.monotonic()
                try:
                    summary, content = self._run_tool(block.name, args)
                    ok = summary.get("ok", True)
                    results.append({"type": "tool_result", "tool_use_id": block.id, "content": content,
                                    **({} if ok else {"is_error": True})})
                except Cancelled:
                    self.emit({"type": "tool_done", "id": block.id, "ok": False, "summary": "stopped"})
                    break
                except Exception as e:  # a bug in a skill: tell Claude instead of crashing the chat
                    summary, ok = {"error": f"{type(e).__name__}: {e}"}, False
                    results.append({"type": "tool_result", "tool_use_id": block.id, "is_error": True,
                                    "content": json.dumps(summary)})
                self.emit({"type": "tool_done", "id": block.id, "ok": ok, "seconds": round(time.monotonic() - t0, 1),
                           "summary": {k: v for k, v in summary.items() if k != "objects"}})
            # every tool_use needs a result, even the ones Stop prevented
            answered = {r["tool_use_id"] for r in results}
            results += [{"type": "tool_result", "tool_use_id": b.id, "is_error": True, "content": "Stopped by the user."}
                        for b in tool_uses if b.id not in answered]
            self.messages.append({"role": "user", "content": results})
            if self._stop.is_set():
                raise Cancelled()
