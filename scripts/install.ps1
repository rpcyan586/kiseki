# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

# Installs Kiseki's firmware builder on Windows, with the Rust it needs:
#
#   irm https://raw.githubusercontent.com/vvuk/kiseki/main/scripts/install.ps1 | iex
#
# The builder makes firmware for a printer whose own computer is too small
# for it (docs/user/04a-building-on-another-machine.md). It needs the
# printer's release: set $env:KISEKI_VERSION first. Run it again to install
# another release. No administrator rights, no Visual Studio.
#
# Variables (docs/user/14d-installer.md, "On Windows"):
#   KISEKI_VERSION            release tag to install (default: the latest)
#   KISEKI_DIR                install directory (default: ~\kiseki)
#   KISEKI_RUST=no            do not install or update Rust
#   KISEKI_FORCE=1            reinstall the release that is already installed
#   KISEKI_NO_MODIFY_PATH=1   leave the user's PATH alone
#   KISEKI_BASE               URL of the directory that holds <tag>/<package>
#
# For Windows PowerShell 5.1 and later. ASCII only: 5.1 reads a file without
# a byte order mark in the system's code page. Everything is in functions
# and the last line starts it, so half a download does nothing.

function Install-KisekiBuilder {
    $ErrorActionPreference = 'Stop'
    # The progress bar of 5.1 makes a download many times slower.
    $ProgressPreference = 'SilentlyContinue'
    [Net.ServicePointManager]::SecurityProtocol =
        [Net.ServicePointManager]::SecurityProtocol -bor [Net.SecurityProtocolType]::Tls12

    $target = 'x86_64-pc-windows-gnu'
    if ($env:OS -ne 'Windows_NT') {
        throw 'this installer is for Windows; on Linux and macOS use install.sh'
    }
    if ($env:PROCESSOR_ARCHITECTURE -ne 'AMD64') {
        throw "only 64-bit x86 Windows is supported, in a 64-bit PowerShell (this one is $env:PROCESSOR_ARCHITECTURE)"
    }
    # Windows' own tar: Git's, which may come first on PATH, takes C: for a host.
    $tar = Join-Path $env:SystemRoot 'System32\tar.exe'
    if (-not (Test-Path -LiteralPath $tar)) {
        throw "no $tar`: Windows 10 version 1803 or newer is needed"
    }

    $dir = if ($env:KISEKI_DIR) { $env:KISEKI_DIR } else { Join-Path $env:USERPROFILE 'kiseki' }
    if ($dir -notmatch '^[A-Za-z]:[\\/]+[^\\/]') {
        throw "KISEKI_DIR must be a full path such as C:\kiseki, not $dir"
    }
    $dir = [IO.Path]::GetFullPath($dir).TrimEnd('\')

    $tag = $env:KISEKI_VERSION
    if (-not $tag) {
        $tag = (Invoke-RestMethod -UseBasicParsing 'https://api.github.com/repos/vvuk/kiseki/releases/latest').tag_name
        if (-not $tag) { throw 'cannot find the latest release; set KISEKI_VERSION' }
    }
    if ($tag -notmatch '^[A-Za-z0-9._+-]+$') { throw "KISEKI_VERSION is not a release tag: $tag" }

    $installed = Get-KisekiRelease $dir
    if ((Test-Path -LiteralPath $dir) -and -not $installed -and (Get-ChildItem -Force -LiteralPath $dir)) {
        throw "$dir exists and is not a Kiseki install; nothing was changed. Install somewhere else with KISEKI_DIR"
    }
    if ($installed -eq $tag -and $env:KISEKI_FORCE -ne '1') {
        Write-Host "Kiseki $tag is already installed in $dir"
    } else {
        Install-KisekiPackage $tag $target $dir $tar
    }

    if ($env:KISEKI_RUST -eq 'no') {
        Write-Host 'Rust: left alone (KISEKI_RUST=no)'
    } else {
        Install-KisekiRust $dir
    }
    Add-KisekiPath (Join-Path $dir 'bin')

    Write-Host ''
    Write-Host "Kiseki's firmware builder $tag is ready." -ForegroundColor Green
    Write-Host 'On the printer, run:   ks-fw build --use-remote-builder'
    Write-Host 'On this computer, run: ks-fw remote-builder --printer <printer-host>'
}

# The release installed in a directory, from its RELEASE file; nothing when
# it holds no builder.
function Get-KisekiRelease([string]$dir) {
    $file = Join-Path $dir 'RELEASE'
    if (-not (Test-Path -LiteralPath $file) -or -not (Test-Path -LiteralPath (Join-Path $dir 'bin\ks-fw.exe'))) {
        return
    }
    foreach ($line in Get-Content -LiteralPath $file) {
        if ($line -match '^id\s+(\S+)') { return $Matches[1] }
    }
}

# Download the package, check it, and put it in place of the installed one.
function Install-KisekiPackage([string]$tag, [string]$target, [string]$dir, [string]$tar) {
    $base = if ($env:KISEKI_BASE) { $env:KISEKI_BASE } else { 'https://github.com/vvuk/kiseki/releases/download' }
    $package = "kiseki-$tag-$target.tar.gz"
    # Beside the install, so that the move into place stays on one drive.
    $work = "$dir.new-$PID"
    $old = "$dir.prev"
    if ((Test-Path -LiteralPath $old) -and -not (Get-KisekiRelease $old)) {
        throw "$old exists and is not a Kiseki install; nothing was changed. Move it away first"
    }
    New-Item -ItemType Directory -Force -Path $work | Out-Null
    try {
        Write-Host "Downloading $package"
        $file = Join-Path $work $package
        $sums = Join-Path $work 'SHA256SUMS'
        try {
            Invoke-WebRequest -UseBasicParsing "$base/$tag/SHA256SUMS" -OutFile $sums
            Invoke-WebRequest -UseBasicParsing "$base/$tag/$package" -OutFile $file
        } catch {
            throw "cannot download the Windows package of release $tag`: $($_.Exception.Message)"
        }
        $want = Get-Content -LiteralPath $sums |
            Where-Object { $_ -match '^([0-9a-f]{64}) [ *](.+)$' -and $Matches[2] -eq $package } |
            ForEach-Object { $_.Substring(0, 64) }
        $got = (Get-FileHash -Algorithm SHA256 -LiteralPath $file).Hash
        if (-not $want) { throw "SHA256SUMS of release $tag does not list $package; nothing was installed" }
        if ($got -ne $want) { throw "$package is damaged: its SHA-256 is not the one in SHA256SUMS; nothing was installed" }

        Write-Host "Unpacking into $dir"
        & $tar -xzf $file -C $work
        if ($LASTEXITCODE -ne 0) { throw "unpacking $package failed (tar exit $LASTEXITCODE)" }
        $new = Join-Path $work 'kiseki'
        if ((Get-KisekiRelease $new) -ne $tag) { throw "$package does not hold release $tag" }

        # Directory.Move renames, or does nothing: Move-Item moves file by file
        # when it cannot rename, and stops half way at one that is open.
        $moved = [bool](Get-KisekiRelease $dir)
        # Not an install, so it is empty: Install-KisekiBuilder looked.
        if (-not $moved -and (Test-Path -LiteralPath $dir)) { Remove-Item -LiteralPath $dir }
        if ($moved) {
            try {
                # Deleted with $work.
                if (Test-Path -LiteralPath $old) { [IO.Directory]::Move($old, (Join-Path $work 'prev')) }
                [IO.Directory]::Move($dir, $old)
            } catch {
                throw "cannot replace $dir`: stop a running ks-fw, close windows open in it, and run this again ($($_.Exception.Message))"
            }
        }
        try {
            [IO.Directory]::Move($new, $dir)
        } catch {
            $why = $_.Exception.Message
            if ($moved) {
                try { [IO.Directory]::Move($old, $dir) } catch { $why += "; the previous install is in $old" }
            }
            throw "cannot put the new release in $dir`: $why"
        }
    } finally {
        # Never the previous install.
        Remove-Item -Recurse -Force -LiteralPath $work -ErrorAction SilentlyContinue
    }
}

# Rust for the firmware build, from rustup. The GNU toolchain, because it
# brings its own linker: the usual one needs Visual Studio's. It is chosen
# for the package's fw directory only, so another default stays as it is.
function Install-KisekiRust([string]$dir) {
    $toolchain = 'stable-x86_64-pc-windows-gnu'
    $cargoHome = if ($env:CARGO_HOME) { $env:CARGO_HOME } else { Join-Path $env:USERPROFILE '.cargo' }
    $cargoBin = Join-Path $cargoHome 'bin'
    $rustup = Get-Command rustup.exe -CommandType Application -ErrorAction SilentlyContinue |
        Select-Object -First 1 -ExpandProperty Source
    if (-not $rustup) { $rustup = Join-Path $cargoBin 'rustup.exe' }

    if (-not (Test-Path -LiteralPath $rustup)) {
        Write-Host 'Installing rustup, from https://win.rustup.rs'
        $init = Join-Path ([IO.Path]::GetTempPath()) "rustup-init-$PID.exe"
        try {
            Invoke-WebRequest -UseBasicParsing 'https://win.rustup.rs/x86_64' -OutFile $init
            $options = @('-y', '--profile', 'minimal', '--default-host', 'x86_64-pc-windows-gnu', '--default-toolchain', $toolchain)
            if ($env:KISEKI_NO_MODIFY_PATH -eq '1') { $options += '--no-modify-path' }
            Invoke-KisekiTool $init $options
        } finally {
            Remove-Item -Force -LiteralPath $init -ErrorAction SilentlyContinue
        }
    }
    # For the rest of this window: a new one gets it from rustup's PATH entry.
    $bin = Split-Path $rustup
    if (($env:Path -split ';') -notcontains $bin) { $env:Path = "$bin;$env:Path" }

    Write-Host 'Installing or updating Rust and the firmware targets'
    Invoke-KisekiTool $rustup @('toolchain', 'install', $toolchain, '--profile', 'minimal', '--no-self-update',
        '--component', 'llvm-tools',
        '--target', 'thumbv6m-none-eabi,thumbv7em-none-eabihf,thumbv7m-none-eabi')
    Invoke-KisekiTool $rustup @('override', 'set', $toolchain, '--path', (Join-Path $dir 'fw'))
}

function Invoke-KisekiTool([string]$program, [string[]]$options) {
    # Its messages come on stderr, which must not count as an error here.
    $ErrorActionPreference = 'Continue'
    & $program @options | Out-Host
    if ($LASTEXITCODE -ne 0) {
        throw "$(Split-Path -Leaf $program) $($options -join ' ') failed (exit $LASTEXITCODE). Run this installer again to continue"
    }
}

# Put a directory on the user's PATH, for new windows and this one. Through
# the registry: the .NET call would write out every %VARIABLE% in it.
function Add-KisekiPath([string]$bin) {
    if (($env:Path -split ';') -notcontains $bin) { $env:Path = "$bin;$env:Path" }
    if ($env:KISEKI_NO_MODIFY_PATH -eq '1') { return }
    $key = [Microsoft.Win32.Registry]::CurrentUser.OpenSubKey('Environment', $true)
    try {
        $path = [string]$key.GetValue('Path', '', [Microsoft.Win32.RegistryValueOptions]::DoNotExpandEnvironmentNames)
        $entries = @($path -split ';' | Where-Object { $_ })
        if ($entries -contains $bin) { return }
        $kind = [Microsoft.Win32.RegistryValueKind]::ExpandString
        if ($key.GetValueNames() -contains 'Path') { $kind = $key.GetValueKind('Path') }
        $key.SetValue('Path', (($entries + $bin) -join ';'), $kind)
    } finally {
        $key.Close()
    }
    # Removing a variable that is not there tells running programs to read
    # the environment again. ($null would arrive as an empty string.)
    [Environment]::SetEnvironmentVariable('KISEKI_INSTALL_NOTIFY', [NullString]::Value, 'User')
    Write-Host "Added $bin to your PATH"
}

try {
    Install-KisekiBuilder
} catch {
    Write-Host "Failed: $($_.Exception.Message)" -ForegroundColor Red
    # `exit` would close the window of someone who piped this into iex.
    if ($PSCommandPath) { exit 1 }
    throw
}
