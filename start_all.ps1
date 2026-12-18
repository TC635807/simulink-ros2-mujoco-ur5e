# 一键同时唤起（Simulink 内置 100 Hz 双向 TCP<->ROS2 桥接模块，零 DDS 冲突、秒级启动）：
#   1. WSL Ubuntu: MuJoCo 3D + ROS 2 桥接节点 + WSL 双向 TCP<->ROS2 透传节点
#   2. WSL Ubuntu: X/Y/Z 滑块目标点与推力控制面板 (Tkinter GUI)
#   3. Windows MATLAB R2024b: 自动打开 Simulink 联仿框图 (ur5e_admittance_ros2_hil.slx)

param(
    [switch]$AutoRunSimulink = $false
)

$ErrorActionPreference = "Stop"
$ProjRoot = Split-Path -Parent $MyInvocation.MyCommand.Path
$MatlabExe = "D:\MATLAB R2024b\bin\matlab.exe"
$DriveLetter = $ProjRoot.Substring(0, 1).ToLower()
$RelUnix = $ProjRoot.Substring(2).Replace("\", "/")
$WslBridgeDir = "/mnt/${DriveLetter}${RelUnix}/ros2_mujoco_bridge"
$MatlabCtrlDir = Join-Path $ProjRoot "matlab_control"

# 确保 .sh 脚本为纯 LF 且无 UTF-8 BOM
$utf8NoBom = New-Object System.Text.UTF8Encoding($false)
foreach ($shName in @("run_sim.sh", "run_target_cli.sh")) {
    $shPath = Join-Path $ProjRoot "ros2_mujoco_bridge\$shName"
    if (Test-Path $shPath) {
        $txt = [System.IO.File]::ReadAllText($shPath, $utf8NoBom).Replace("`r`n", "`n")
        [System.IO.File]::WriteAllText($shPath, $txt, $utf8NoBom)
    }
}

$env:ROS_DOMAIN_ID = "42"

Write-Host "[1/3] 启动 WSL MuJoCo 3D + ROS 2 桥接窗口..." -ForegroundColor Cyan
Start-Process -FilePath "wsl.exe" -ArgumentList @(
    "-d", "Ubuntu", "--", "bash", "${WslBridgeDir}/run_sim.sh", "realtime", "100"
)

Start-Sleep -Seconds 2

Write-Host "[2/3] 启动 X/Y/Z 滑块目标点控制面板..." -ForegroundColor Cyan
Start-Process -FilePath "wsl.exe" -ArgumentList @(
    "-d", "Ubuntu", "--", "bash", "${WslBridgeDir}/run_target_cli.sh"
)

Write-Host "[3/3] 启动 MATLAB 并打开 Simulink 联仿模型..." -ForegroundColor Cyan
$autoFlag = if ($AutoRunSimulink) { "true" } else { "false" }
Start-Process -FilePath $MatlabExe -ArgumentList @("-sd", $MatlabCtrlDir, "-r", "startup_hil($autoFlag);")

Write-Host "全部组件已唤起！在 Simulink 中点 Run，拖动滑块即可实时驱动 MuJoCo 机械臂！" -ForegroundColor Green
