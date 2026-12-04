/*
 * Hand control: your webcam watches your hand and the arm copies it.
 *
 *   hand left / right      -> arm left / right
 *   hand up / down         -> arm up / down
 *   hand closer to camera  -> arm reaches forward
 *   twist your hand        -> twist the gripper
 *   pinch thumb + finger   -> close the gripper; open your fingers -> let go
 *
 * Hand tracking is Google's MediaPipe Hand Landmarker, run entirely in this
 * browser (the camera picture never leaves your computer). It gives 21
 * points on the hand; YoruHand.map() turns them into an arm target.
 *
 *   YoruHand.start({ video, overlay, onTarget(t), onGrip(closed), onStatus(text) })
 *   YoruHand.stop()
 *   YoruHand.map(landmarks, calib) -> {x, y, z, yaw, pinch, size}   (pure: testable)
 */
(function (root) {
  "use strict";
  const MP = "https://cdn.jsdelivr.net/npm/@mediapipe/tasks-vision@0.10.14";
  const MODEL = "https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task";
  const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
  const d2 = (a, b) => Math.hypot(a.x - b.x, a.y - b.y);
  // landmark numbers (MediaPipe): 0 wrist, 4 thumb tip, 8 index tip, 5 index knuckle, 9 middle knuckle, 17 little-finger knuckle
  const BONES = [[0, 1], [1, 2], [2, 3], [3, 4], [0, 5], [5, 6], [6, 7], [7, 8], [5, 9], [9, 10], [10, 11], [11, 12],
                 [9, 13], [13, 14], [14, 15], [15, 16], [13, 17], [17, 18], [18, 19], [19, 20], [0, 17]];

  /**
   * 21 landmarks (x, y in 0..1 of the camera picture, not mirrored) -> where
   * the hand should be. calib.size: the hand's size in the picture at your
   * comfortable middle distance (measured when the hand first appears).
   */
  function map(lm, calib) {
    const size = (d2(lm[0], lm[9]) + d2(lm[5], lm[17])) / 2; // palm size in the picture: bigger = closer
    const right = 1 - lm[9].x; // the webcam sees you mirrored: your right is the picture's left
    const pinch = d2(lm[4], lm[8]) / Math.max(size, 1e-6);
    // twist: the wrist -> middle knuckle line, 0 when the hand points straight up
    const roll = Math.atan2(-(lm[9].x - lm[0].x), -(lm[9].y - lm[0].y));
    return {
      x: clamp(0.35 + (size / (calib.size || size) - 1) * 0.6, 0.2, 0.5),
      y: clamp((right - 0.5) * 0.8, -0.3, 0.3),
      z: clamp(0.03 + (1 - lm[9].y) * 0.34, 0.03, 0.33),
      yaw: clamp(roll, -Math.PI / 2, Math.PI / 2),
      pinch, size,
    };
  }

  let landmarker = null, stream = null, running = false, raf = 0;
  async function load() {
    if (landmarker) return landmarker;
    const { HandLandmarker, FilesetResolver } = await import(`${MP}/vision_bundle.mjs`);
    const files = await FilesetResolver.forVisionTasks(`${MP}/wasm`);
    landmarker = await HandLandmarker.createFromOptions(files, {
      baseOptions: { modelAssetPath: MODEL, delegate: "GPU" }, runningMode: "VIDEO", numHands: 1,
    });
    return landmarker;
  }

  async function start(opts) {
    const { video, overlay, onTarget, onGrip, onStatus } = opts;
    onStatus("Loading hand tracking…");
    try {
      await load();
    } catch (e) {
      onStatus("Couldn't load hand tracking (it needs the internet the first time): " + e.message);
      return false;
    }
    try {
      stream = await navigator.mediaDevices.getUserMedia({ video: { width: 640, height: 480 }, audio: false });
    } catch (e) {
      onStatus("No camera: " + (e.name === "NotAllowedError" ? "allow the camera for this page" : e.message));
      return false;
    }
    video.srcObject = stream;
    await video.play();
    running = true;
    const calibSizes = [], calib = { size: 0 };
    let smooth = null, closed = false, lastT = -1, seen = 0;
    const g = overlay.getContext("2d");
    const loop = () => {
      if (!running) return;
      raf = requestAnimationFrame(loop);
      if (video.currentTime === lastT) return;
      lastT = video.currentTime;
      const res = landmarker.detectForVideo(video, performance.now());
      overlay.width = video.videoWidth; overlay.height = video.videoHeight;
      g.clearRect(0, 0, overlay.width, overlay.height);
      const lm = res.landmarks && res.landmarks[0];
      if (!lm) {
        seen = 0;
        onStatus(calib.size ? "Show me your hand again" : "Show me your hand, palm towards the camera");
        return;
      }
      // the skeleton (drawn mirrored, like a mirror)
      g.strokeStyle = closed ? "#4fd1a5" : "#9b87f5"; g.lineWidth = 3;
      const P = (p) => [(1 - p.x) * overlay.width, p.y * overlay.height];
      for (const [a, b] of BONES) { g.beginPath(); g.moveTo(...P(lm[a])); g.lineTo(...P(lm[b])); g.stroke(); }
      if (!calib.size) { // first half second: learn how big your hand looks at a comfortable distance
        calibSizes.push((d2(lm[0], lm[9]) + d2(lm[5], lm[17])) / 2);
        onStatus("Hold still a moment…");
        if (calibSizes.length >= 15) calib.size = calibSizes.sort((a, b) => a - b)[7];
        return;
      }
      const t = map(lm, calib);
      if (++seen < 3) return; // ignore a hand that's just flashed past
      if (!smooth) smooth = { ...t };
      for (const k of ["x", "y", "z", "yaw"]) smooth[k] += 0.35 * (t[k] - smooth[k]);
      onTarget({ x: smooth.x, y: smooth.y, z: smooth.z, yaw: smooth.yaw });
      if (!closed && t.pinch < 0.35) { closed = true; onGrip(true); }   // a bit of a gap between the two,
      else if (closed && t.pinch > 0.6) { closed = false; onGrip(false); } // so it doesn't flicker
      onStatus(closed ? "Gripping: open your fingers to let go" : "Following your hand · pinch to grip");
    };
    loop();
    return true;
  }

  function stop() {
    running = false;
    cancelAnimationFrame(raf);
    if (stream) stream.getTracks().forEach((t) => t.stop());
    stream = null;
  }

  root.YoruHand = { start, stop, map, BONES };
})(typeof window !== "undefined" ? window : globalThis);
