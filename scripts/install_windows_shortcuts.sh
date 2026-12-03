#!/bin/bash
# Put "Yoru Arm" shortcuts on the Windows desktop (run once from WSL).
set -e
LOCAL=$(wslpath "$(powershell.exe -NoProfile -Command '[Environment]::GetFolderPath("LocalApplicationData")' | tr -d '\r')")
DEST="$LOCAL/YoruArm"
mkdir -p "$DEST"
cp ~/robotic_arm/windows/*.bat ~/robotic_arm/windows/yoru_arm.ico "$DEST/"
WDEST=$(wslpath -w "$DEST")
powershell.exe -NoProfile -Command "
\$desk = [Environment]::GetFolderPath('Desktop'); \$sh = New-Object -ComObject WScript.Shell
foreach (\$n in @('Yoru Arm', 'Yoru Arm (full)')) {
  \$l = \$sh.CreateShortcut((Join-Path \$desk (\$n + '.lnk')))
  \$l.TargetPath = Join-Path '$WDEST' (\$n + '.bat')
  \$l.WorkingDirectory = '$WDEST'
  \$l.IconLocation = (Join-Path '$WDEST' 'yoru_arm.ico') + ',0'
  \$l.Description = 'Start the Yoru Arm robot simulation and open it in the browser'
  \$l.WindowStyle = 7
  \$l.Save()
}" | tr -d '\r'
echo "Shortcuts created on the Windows desktop: 'Yoru Arm' and 'Yoru Arm (full)'."
