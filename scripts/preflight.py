"""部署前只读检查。对指定的一台已授权 SSH 主机核对身份、安装与体验文件，不启动仿真。"""

import base64
import json
from pathlib import PureWindowsPath
import re

from simctl.compat import RC22, profile_for


def root_token(value):
    """只接受目标 Windows 主机上的绝对本地目录。路径作为 UTF-8 数据传输，不拼进 PowerShell。"""
    if value is None:
        return ""
    if (not isinstance(value, str) or not re.fullmatch(r"[A-Za-z]:[\\/].+", value)
            or any(ch in value[2:] for ch in ':*?"<>|') or len(value) > 240 or not value.isprintable()):
        raise ValueError("Isaac Sim 路径必须是绝对本地目录")
    path = PureWindowsPath(value)
    if len(path.parts) < 2 or any(part in (".", "..") or part.endswith((" ", ".")) for part in path.parts[1:]):
        raise ValueError("目录不能含上级跳转或含糊的结尾")
    return base64.b64encode(str(path).encode("utf-8")).decode("ascii")


def inspect_installation(command, target, expected_host=None, isaac_root=None):
    """返回静态就绪情况。即使文件齐全，渲染、GPU 物理和桌面权限仍需在新主机上实测。"""
    token = root_token(isaac_root)
    read = rf"""
        $homeDir='C:\SimCtl';
        $exists=Test-Path -LiteralPath $homeDir;
        $owned=$exists -and (Test-Path -LiteralPath "$homeDir\.simctl-v1" -PathType Leaf) -and
          !((Get-Item -LiteralPath $homeDir).Attributes.HasFlag([IO.FileAttributes]::ReparsePoint));
        $install='C:\isaacsim';
        if('{token}'){{$install=[Text.Encoding]::UTF8.GetString([Convert]::FromBase64String('{token}'))}}
        elseif($owned -and (Test-Path -LiteralPath "$homeDir\isaac-root.txt" -PathType Leaf)){{
            $install=[IO.File]::ReadAllText("$homeDir\isaac-root.txt").Trim()
        }};
        $build=$null;
        if($install -notmatch '^[a-zA-Z]:[\\/]'){{throw 'Invalid installation path'}};
        if(Test-Path -LiteralPath "$install\VERSION" -PathType Leaf){{$build=[IO.File]::ReadAllText("$install\VERSION").Trim()}};
        $apps=@();
        if(Test-Path -LiteralPath "$install\apps" -PathType Container){{
            $apps=@(Get-ChildItem -LiteralPath "$install\apps" -File -Filter 'isaacsim.exp.*.kit' | ForEach-Object {{$_.Name}})
        }};
        $facts=@{{
          computer=$env:COMPUTERNAME; build=$build; experiences=$apps;
          platform=$env:PROCESSOR_ARCHITECTURE;
          path_b64=[Convert]::ToBase64String([Text.Encoding]::UTF8.GetBytes($install));
          kit=(Test-Path -LiteralPath "$install\kit\kit.exe" -PathType Leaf);
          available=(!$exists -or $owned); managed=$owned;
          runtime=($owned -and (Test-Path -LiteralPath "$homeDir\runtime\python.exe" -PathType Leaf));
          solver_stamp=($owned -and (Test-Path -LiteralPath "$homeDir\solver\installed.sha256" -PathType Leaf));
          asset=($owned -and (Test-Path -LiteralPath "$homeDir\assets\franka63\franka.usda" -PathType Leaf));
        }};
        [Console]::WriteLine(($facts | ConvertTo-Json -Depth 4 -Compress))
    """
    facts = json.loads(command(target, read))
    facts["isaac_root"] = base64.b64decode(facts.pop("path_b64"), validate=True).decode("utf-8")
    root_token(facts["isaac_root"])
    profile = profile_for(facts["build"])
    matched = expected_host is None or facts["computer"].casefold() == expected_host.casefold()
    names = profile or RC22
    experiences = facts.pop("experiences")
    displays = [d for d in ("desktop", "headless", "state") if names.experience(d) in experiences]
    allowed = (matched and facts["platform"] == "AMD64" and facts["available"] and
               bool(profile) and facts["kit"] and bool(displays))
    return dict(schema="simctl.preflight/1", target=target, identity_matched=matched, **facts,
                adapter=profile.adapter if profile else None, experience_files=displays,
                installation_compatible=allowed, runtime_probed=False, offsite_tested=False)
