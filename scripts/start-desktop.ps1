# 由 SSH 登录用户手动发起一次启动。在其已登录的桌面运行无窗口宿主，
# 不存储密码、不增加开机项。创建的临时启动项没有触发器，启动后立即注销。
$ErrorActionPreference = 'Stop'
$homeDir = 'C:\SimCtl'
$owner = [Security.Principal.WindowsIdentity]::GetCurrent().Name
$desktop = Get-CimInstance -ClassName Win32_ComputerSystem
$windows = @(Get-Process -Name explorer -IncludeUserName -ErrorAction SilentlyContinue |
    Where-Object { $_.UserName -eq $owner -and $_.SessionId -gt 0 })
if ($desktop.UserName -ne $owner -or $windows.Count -ne 1) {
    Write-Output 'NO_DESKTOP'
    exit 32
}
$name = 'SimCtl-Manual-' + [guid]::NewGuid().ToString('N')
$service = New-Object -ComObject Schedule.Service
$service.Connect()
$root = $service.GetFolder('\')
$def = $service.NewTask(0)
$def.Principal.UserId = $owner
$def.Principal.LogonType = 3
$def.Principal.RunLevel = 0
$def.Settings.DisallowStartIfOnBatteries = $false
$def.Settings.StopIfGoingOnBatteries = $false
$def.Settings.ExecutionTimeLimit = 'PT0S'
$action = $def.Actions.Create(0)
$action.Path = "$homeDir\runtime\pythonw.exe"
$action.WorkingDirectory = $homeDir
$action.Arguments = '-I -B -X utf8 C:\SimCtl\entry.py serve'
if ($def.Triggers.Count -ne 0 -or $def.Principal.RunLevel -ne 0) { exit 35 }
$item = $root.RegisterTaskDefinition($name, $def, 2, $owner, $null, 3)
try {
    $job = $item.RunEx($null, 4, [int]$windows[0].SessionId, $null)
    for ($i = 0; $i -lt 50; $i++) {
        Start-Sleep -Milliseconds 100
        if ($job.State -eq 4) { break }
    }
} finally {
    $root.DeleteTask($name, 0)
}
