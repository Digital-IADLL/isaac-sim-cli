"""按哈希发布私有副本。手动部署，不写防火墙、开机启动、Isaac Sim 安装目录或 SSH 配置。"""

import argparse
import json
from pathlib import Path
import subprocess
import sys
import zipfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from scripts.prepare import CACHE, PACKAGES, digest, fetch
from scripts.preflight import inspect_installation, root_token
from simctl.transport import OPTIONS, host_name, ssh_command


def command(target, lines):
    """远端使用 Windows PowerShell 5.1。只发送本脚本内的部署语句，不插入任意业务参数。"""
    script = " ".join(s.strip() for s in lines.splitlines())
    body = "try { $ErrorActionPreference='Stop'; " + script
    body += " } catch { [Console]::Error.WriteLine($_.Exception.Message); exit 2 }\n"
    cmd = ssh_command(target, "powershell.exe -NoProfile -NonInteractive -NoLogo -Command -")
    out = subprocess.run(cmd, input=body.encode("ascii"), stdout=subprocess.PIPE, timeout=150)
    out.check_returncode()
    return out.stdout.decode("utf-8", "replace").strip()


def copy(target, files):
    paths = [str(p) for p in files]
    if not paths:
        return
    # scp 的 -T 与 ssh 的 -T 含义不同，绝不关闭文件名校验。
    flags = [s for s in OPTIONS if s != "-T"]
    subprocess.run(["scp.exe", "-q", *flags, *paths, target + ":C:/SimCtl/packages/"],
                   timeout=240, check=True)


def package():
    """以固定顺序归档部署需要的自有文件。证据、依赖、测试、密钥不进入发布包。"""
    CACHE.mkdir(exist_ok=True)
    path = CACHE / "bundle.zip"
    with zipfile.ZipFile(path, "w", compression=zipfile.ZIP_DEFLATED) as out:
        for folder in ("simctl", "simhost", "experiments", "robotsimulation.simctl", "geometry", "planning", "solvers", "validation", "scripts"):
            for item in sorted((ROOT / folder).rglob("*")):
                if item.is_file() and (item.suffix in {".py", ".toml", ".ps1"} or item.name in {
                        "windows.lock.json", "franka.lock.json", "replay.html", "watch.html"}):
                    if item.is_symlink() or not item.resolve().is_relative_to(ROOT / folder):
                        raise ValueError("不发布外部链接")
                    info = zipfile.ZipInfo(item.relative_to(ROOT).as_posix())
                    out.writestr(info, item.read_bytes(), compress_type=zipfile.ZIP_DEFLATED)
    checksum = digest(path)
    final = CACHE / (checksum[:16] + ".zip")
    path.replace(final)
    return final, checksum


def install_runtime(target, expected_host, solver):
    # 已存在的非本项目目录不接管。只给当前用户和 SYSTEM 授予新目录的继承权限。
    who = f"if($env:COMPUTERNAME -ne '{expected_host}'){{throw 'Wrong computer'}};" if expected_host else ""
    result = command(target, who + r"""
        $root='C:\SimCtl';
        if(!(Test-Path -LiteralPath $root)){
            $folder=New-Item -ItemType Directory -Path $root;
            $acl=Get-Acl -LiteralPath $folder.FullName;
            $acl.SetAccessRuleProtection($true,$false);
            $sid=[Security.Principal.WindowsIdentity]::GetCurrent().User;
            foreach($id in @($sid,[Security.Principal.SecurityIdentifier]::new('S-1-5-18'))){
                $acl.AddAccessRule([Security.AccessControl.FileSystemAccessRule]::new($id,'FullControl','ContainerInherit,ObjectInherit','None','Allow'))
            };
            Set-Acl -LiteralPath $root -AclObject $acl;
            New-Item -ItemType File -Path "$root\.simctl-v1" | Out-Null
        };
        if(!(Test-Path -LiteralPath "$root\.simctl-v1" -PathType Leaf) -or
            (Get-Item -LiteralPath $root).Attributes.HasFlag([IO.FileAttributes]::ReparsePoint)){throw 'Unknown deployment root'};
        foreach($name in 'packages','state','releases'){
            $p=Join-Path $root $name;
            if(!(Test-Path -LiteralPath $p)){New-Item -ItemType Directory -Path $p | Out-Null};
            if((Get-Item -LiteralPath $p).Attributes.HasFlag([IO.FileAttributes]::ReparsePoint)){throw 'Unexpected junction'}
        };
        Write-Output 'ROOT_OK';
        Get-ChildItem -LiteralPath "$root\packages" -File | ForEach-Object { (Get-FileHash -LiteralPath $_.FullName).Hash.ToLowerInvariant() };
    """)
    if not result.startswith("ROOT_OK"):
        raise RuntimeError("无法校验部署目录")
    known = result.splitlines()
    downloads = []
    for spec in PACKAGES.values():
        if spec["role"] == "runtime" or (solver and spec["role"] == "solver"):
            if spec["sha256"] not in known:
                downloads.append(fetch(spec))
    copy(target, downloads)
    spec = PACKAGES["python"]
    filename = spec["url"].split("/")[-1]
    result = command(target, rf"""
        $root='C:\SimCtl'; $zip="$root\packages\{filename}";
        if((Get-FileHash -LiteralPath $zip).Hash -ne '{spec["sha256"]}'){{throw 'Runtime checksum mismatch'}};
        if(!(Test-Path -LiteralPath "$root\runtime")){{
            $tmp=New-Item -ItemType Directory -Path (Join-Path $root ('runtime-'+[guid]::NewGuid().ToString('N')));
            tar.exe -xf $zip -C $tmp.FullName;
            if($LASTEXITCODE -ne 0){{throw 'Runtime extraction failed'}};
            Rename-Item -LiteralPath $tmp.FullName -NewName 'runtime'
        }};
        if(!(Test-Path -LiteralPath "$root\runtime\python.exe")){{throw 'Missing runtime'}};
        & "$root\runtime\python.exe" -I -B --version;
    """)
    if "Python " + spec["version"] not in result:
        raise RuntimeError(f"Python 版本不符合锁文件 {result}")
    print(f"{target}  {result}", flush=True)


def publish(target, solver, franka=False, isaac_root=None):
    token = root_token(isaac_root)
    path, sha = package()
    copy(target, [path])
    flag = ("--solver" if solver else "") + (" --franka" if franka else "")
    if token:
        flag += " --root-token=" + token
    result = command(target, rf"""
        $root='C:\SimCtl'; $zip="$root\packages\{path.name}"; $dest="$root\releases\{path.stem}";
        if((Get-FileHash -LiteralPath $zip).Hash -ne '{sha}'){{throw 'Release checksum mismatch'}};
        if(!(Test-Path -LiteralPath $dest)){{
            $tmp=New-Item -ItemType Directory -Path (Join-Path "$root\releases" ('stage-'+[guid]::NewGuid().ToString('N')));
            tar.exe -xf $zip -C $tmp.FullName;
            if($LASTEXITCODE -ne 0){{throw 'Release extraction failed'}};
            Rename-Item -LiteralPath $tmp.FullName -NewName '{path.stem}'
        }};
        & "$root\runtime\python.exe" -I -B -X utf8 "$dest\scripts\activate.py" {flag};
        if($LASTEXITCODE -ne 0){{throw 'Activation failed'}};
    """)
    if "Activated " + path.stem not in result:
        raise RuntimeError(result)
    print(result)


def main():
    parser = argparse.ArgumentParser(description="通过已验证的 SSH 入口部署到当前 Windows 登录用户")
    parser.add_argument("--target", default="isaac-lan")
    parser.add_argument("--expected-host", help="可选的远端计算机名复核")
    parser.add_argument("--check", action="store_true", help="只读检查安装文件、目标名称和兼容表，不上传或切换版本")
    parser.add_argument("--isaac-root", help="目标机本地 Isaac Sim 安装目录，省略时保留既有选择")
    parser.add_argument("--without-solver", action="store_true")
    parser.add_argument("--runtime-only", action="store_true")
    parser.add_argument("--franka", action="store_true", help="在远端核对并补齐指定 Panda 资产")
    opts = parser.parse_args()
    target = host_name(opts.target)
    expected = host_name(opts.expected_host) if opts.expected_host else None
    if opts.runtime_only and opts.isaac_root and not opts.check:
        parser.error("--runtime-only 不更换安装路径")
    if opts.check or opts.isaac_root:
        try:
            check = inspect_installation(command, target, expected, opts.isaac_root)
        except ValueError as exc:
            parser.error(str(exc))
        print(json.dumps(check, ensure_ascii=False, sort_keys=True), flush=True)
        if not check["installation_compatible"]:
            raise SystemExit(4)
        if opts.check:
            return
    install_runtime(target, expected, not opts.without_solver)
    if not opts.runtime_only:
        publish(target, not opts.without_solver, opts.franka, opts.isaac_root)


if __name__ == "__main__":
    main()
