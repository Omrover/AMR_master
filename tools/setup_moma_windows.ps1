<#
.SYNOPSIS
  Prepara otra laptop Windows 11 para desarrollar MoMa en paralelo: repos, Claude Code,
  memoria y contexto de Claude, herramientas y acceso SSH a la NUC.

.DESCRIPTION
  1) En la laptop que ya tiene todo, exporta lo que NO esta en git:
       powershell -ExecutionPolicy Bypass -File .\setup_moma_windows.ps1 -Export [-Lite]
     Crea moma_bundle.zip en el Escritorio con:
       - archivos de MoMa fuera de los repos (CLAUDE.md, .claude\ con el skill de graphify,
         instructions.md, hardware\, celda_man\, eth_ejemplo\, vision_quest\, graphify-out\)
       - la memoria de Claude Code de este proyecto y sus ajustes de usuario (tema, modelo)
       - la llave PUBLICA del host de la NUC (para ssh moma-nuc sin aviso)
     NO incluye secretos: .env, llaves privadas, tokens de GitHub o de Claude, credenciales
     de Optix. -Lite deja fuera eth_ejemplo, vision_quest y graphify-out (~200 MB; el grafo
     se regenera con "graphify update .").

  2) En la laptop nueva (copia el zip y este script):
       powershell -ExecutionPolicy Bypass -File .\setup_moma_windows.ps1 -Install -Bundle .\moma_bundle.zip
     - instala con winget: Git, Python 3.12, GitHub CLI, zig, uv y VS Code (si faltan)
     - instala Claude Code (instalador oficial) y graphify (uv tool install graphifyy)
     - instala pytest, numpy, opencv, pyyaml y paho-mqtt para las pruebas locales
     - clona los 5 repos de github.com/Omrover en -Root (por defecto %USERPROFILE%\MoMa)
     - restaura la memoria de Claude en la carpeta de proyecto que le toca a -Root
     - crea una llave SSH (si no hay) y el alias "ssh moma-nuc"
     Las partes interactivas (login de GitHub, contrasena de la NUC, login de Claude) las
     pide en la terminal. Se puede correr otra vez: lo que ya existe no se toca.

.PARAMETER Root
  Carpeta de MoMa. Export: por defecto la que contiene este script (MoMa\AMR_master\tools).
  Install: por defecto %USERPROFILE%\MoMa.

.PARAMETER NucIp
  IP actual de la NUC (cambia con la red: "hostname -I" en la NUC).
#>
[CmdletBinding()]
param(
    [switch]$Export,
    [switch]$Install,
    [string]$Bundle = '',
    [string]$Root = '',
    [switch]$Lite,
    [switch]$SkipTools,
    [string]$NucIp = '192.168.3.13',
    [string]$NucUser = 'ciberfisicos2'
)

$ErrorActionPreference = 'Stop'
$NucIpGiven = $PSBoundParameters.ContainsKey('NucIp')
$NucHostKey = ''
$Repos = @('AMR_master', 'AMR_LLC', 'AMR_arm', 'AMR_localization', 'Navigation')
$Org = 'https://github.com/Omrover'
$NucFingerprint = 'SHA256:lifYrgLYzqwfE/sUHj3xKRr5YgXzzeEBZyagADdRY/M'
$Utf8 = New-Object System.Text.UTF8Encoding($false)
Add-Type -AssemblyName System.IO.Compression.FileSystem

function Write-Step([string]$msg) { Write-Host ''; Write-Host "== $msg" -ForegroundColor Cyan }
function Test-Cmd([string]$name) { return [bool](Get-Command $name -ErrorAction SilentlyContinue) }

# Carpeta de proyecto de Claude Code: C:\Users\x\MoMa -> C--Users-x-MoMa
function Get-ProjectKey([string]$path) { return ($path.TrimEnd('\') -replace '[:\\/]', '-') }

function Update-SessionPath {
    $env:Path = [Environment]::GetEnvironmentVariable('Path', 'Machine') + ';' +
                [Environment]::GetEnvironmentVariable('Path', 'User')
    $local = Join-Path $env:USERPROFILE '.local\bin'
    if ((Test-Path $local) -and ($env:Path -notlike "*$local*")) { $env:Path = "$local;$env:Path" }
}

# ----------------------------------------------------------------------------- Export

function Invoke-Export {
    if (-not $script:Root) { $script:Root = Split-Path (Split-Path $PSScriptRoot -Parent) -Parent }
    if (-not (Test-Path (Join-Path $script:Root 'AMR_master'))) {
        throw "No encuentro $script:Root\AMR_master: indica la carpeta de MoMa con -Root"
    }
    if (-not $script:Bundle) {
        $script:Bundle = Join-Path ([Environment]::GetFolderPath('Desktop')) 'moma_bundle.zip'
    }
    $stage = Join-Path $env:TEMP ('moma_bundle_' + [guid]::NewGuid().ToString('N'))
    $rootOut = Join-Path $stage 'moma_root'
    New-Item -ItemType Directory -Path $rootOut -Force | Out-Null

    Write-Step "Archivos de $script:Root fuera de los repos"
    $skip = $Repos + @('.venv', '.git', '__pycache__')
    if ($Lite) { $skip += @('eth_ejemplo', 'vision_quest', 'graphify-out') }
    foreach ($item in Get-ChildItem -LiteralPath $script:Root -Force) {
        if ($skip -contains $item.Name) { continue }
        if ($item.Name -like '.env*' -or $item.Name -like '*.env') {
            Write-Host "  (secreto, no se copia) $($item.Name)"; continue
        }
        Copy-Item -LiteralPath $item.FullName -Destination $rootOut -Recurse -Force
        Write-Host "  $($item.Name)"
    }
    Get-ChildItem -LiteralPath $rootOut -Recurse -Force -Directory -Filter '__pycache__' |
        Remove-Item -Recurse -Force
    $localSettings = Join-Path $rootOut '.claude\settings.local.json'
    if (Test-Path $localSettings) { Remove-Item $localSettings -Force }

    Write-Step 'Memoria y ajustes de Claude Code'
    $key = Get-ProjectKey $script:Root
    $mem = Join-Path $env:USERPROFILE ".claude\projects\$key\memory"
    if (Test-Path $mem) {
        Copy-Item -LiteralPath $mem -Destination (Join-Path $stage 'claude_memory') -Recurse
        Write-Host "  memoria: $mem"
    } else {
        Write-Warning "No hay memoria de Claude en $mem"
    }
    $userSettings = Join-Path $env:USERPROFILE '.claude\settings.json'
    if (Test-Path $userSettings) {
        Copy-Item $userSettings (Join-Path $stage 'claude_user_settings.json')
    }

    Write-Step 'Llave publica del host de la NUC'
    $line = & ssh-keygen -F $NucIp 2>$null | Where-Object { $_ -and -not $_.StartsWith('#') } |
        Select-Object -First 1
    if ($line) {
        $parts = $line -split '\s+'
        [IO.File]::WriteAllText((Join-Path $stage 'nuc_host_key.txt'),
                                "$($parts[1]) $($parts[2])", $Utf8)
        Write-Host "  $($parts[1]) de $NucIp"
    } else {
        Write-Warning "No encontre $NucIp en known_hosts: la laptop nueva preguntara la llave la primera vez"
    }

    $manifest = [ordered]@{
        exported    = (Get-Date -Format s)
        source_root = $script:Root
        source_home = $env:USERPROFILE
        nuc_ip      = $NucIp
        nuc_user    = $NucUser
        lite        = [bool]$Lite
    }
    [IO.File]::WriteAllText((Join-Path $stage 'manifest.json'),
                            ($manifest | ConvertTo-Json), $Utf8)

    Write-Step "Empaquetando en $script:Bundle"
    if (Test-Path $script:Bundle) { Remove-Item $script:Bundle -Force }
    [IO.Compression.ZipFile]::CreateFromDirectory($stage, $script:Bundle,
        [IO.Compression.CompressionLevel]::Optimal, $false)
    Remove-Item $stage -Recurse -Force
    $mb = [math]::Round((Get-Item $script:Bundle).Length / 1MB, 1)
    Write-Host "Listo: $script:Bundle ($mb MB). Copialo a la otra laptop junto con este script." -ForegroundColor Green
}

# ----------------------------------------------------------------------------- Install

function Install-WingetPackage([string]$id, [string]$cmd) {
    if ($cmd -and (Test-Cmd $cmd)) { Write-Host "  $id ya esta"; return }
    Write-Host "  instalando $id ..."
    & winget install --id $id -e --silent --accept-package-agreements --accept-source-agreements |
        Out-Host
}

function Install-Tools {
    Write-Step 'Herramientas (winget)'
    if (-not (Test-Cmd 'winget')) { throw 'Falta winget: instala "App Installer" desde Microsoft Store' }
    Install-WingetPackage 'Git.Git' 'git'
    Install-WingetPackage 'Python.Python.3.12' 'py'
    Install-WingetPackage 'GitHub.cli' 'gh'
    Install-WingetPackage 'zig.zig' 'zig'
    Install-WingetPackage 'astral-sh.uv' 'uv'
    Install-WingetPackage 'Microsoft.VisualStudioCode' 'code'
    Update-SessionPath

    Write-Step 'Claude Code'
    if (Test-Cmd 'claude') {
        Write-Host '  ya esta'
    } else {
        Invoke-RestMethod 'https://claude.ai/install.ps1' | Invoke-Expression
        Update-SessionPath
    }

    Write-Step 'graphify (grafo del codigo que usa Claude)'
    if (Test-Cmd 'graphify') { Write-Host '  ya esta' } else { & uv tool install graphifyy; Update-SessionPath }

    Write-Step 'Librerias de Python para las pruebas locales'
    & py -3 -m pip install --user --upgrade pytest numpy opencv-python pyyaml paho-mqtt | Out-Host
}

function Initialize-Git {
    Write-Step 'Git y GitHub'
    if (-not (& git config --global user.name)) {
        $name = Read-Host 'Nombre para los commits (git user.name)'
        if ($name) { & git config --global user.name $name }
    }
    if (-not (& git config --global user.email)) {
        $mail = Read-Host 'Correo para los commits (git user.email)'
        if ($mail) { & git config --global user.email $mail }
    }
    if (Test-Cmd 'gh') {
        & gh auth status 2>$null | Out-Null
        if ($LASTEXITCODE -ne 0) { & gh auth login --hostname github.com --git-protocol https --web }
        & gh auth setup-git
    }
}

function Sync-Repos {
    Write-Step "Repos en $script:Root"
    New-Item -ItemType Directory -Path $script:Root -Force | Out-Null
    foreach ($r in $Repos) {
        $dst = Join-Path $script:Root $r
        if (Test-Path (Join-Path $dst '.git')) {
            Write-Host "  ${r}: pull"
            & git -C $dst pull --ff-only
        } else {
            Write-Host "  ${r}: clone"
            & git clone "$Org/$r.git" $dst
        }
        if ($LASTEXITCODE -ne 0) { Write-Warning "$r fallo (permisos en la org Omrover?)" }
    }
}

function Restore-Bundle {
    Write-Step "Restaurando $script:Bundle"
    $tmp = Join-Path $env:TEMP ('moma_restore_' + [guid]::NewGuid().ToString('N'))
    [IO.Compression.ZipFile]::ExtractToDirectory($script:Bundle, $tmp)
    $manifest = [IO.File]::ReadAllText((Join-Path $tmp 'manifest.json'), $Utf8) | ConvertFrom-Json

    $mroot = Join-Path $tmp 'moma_root'
    New-Item -ItemType Directory -Path $script:Root -Force | Out-Null
    foreach ($item in Get-ChildItem -LiteralPath $mroot -Force) {
        $target = Join-Path $script:Root $item.Name
        if (Test-Path -LiteralPath $target) { Write-Host "  ya existe $($item.Name): no se toca"; continue }
        Copy-Item -LiteralPath $item.FullName -Destination $script:Root -Recurse
        Write-Host "  $($item.Name)"
    }

    $memSrc = Join-Path $tmp 'claude_memory'
    if (Test-Path $memSrc) {
        $memDst = Join-Path $env:USERPROFILE (".claude\projects\" + (Get-ProjectKey $script:Root) + '\memory')
        if ((Test-Path $memDst) -and (Get-ChildItem $memDst -File -ErrorAction SilentlyContinue)) {
            $backup = "$memDst.bak_" + (Get-Date -Format 'yyyyMMdd_HHmmss')
            Copy-Item $memDst $backup -Recurse
            Write-Host "  memoria anterior respaldada en $backup"
        }
        New-Item -ItemType Directory -Path $memDst -Force | Out-Null
        foreach ($f in Get-ChildItem $memSrc -File) {
            # Las rutas de la otra laptop se cambian por las de esta.
            # En una pasada (marcadores), para no reemplazar dos veces la misma ruta.
            $text = [IO.File]::ReadAllText($f.FullName, $Utf8)
            $text = $text.Replace($manifest.source_root, '@@MOMA_ROOT@@')
            $text = $text.Replace($manifest.source_home, '@@MOMA_HOME@@')
            $text = $text.Replace('@@MOMA_ROOT@@', $script:Root).Replace('@@MOMA_HOME@@', $env:USERPROFILE)
            [IO.File]::WriteAllText((Join-Path $memDst $f.Name), $text, $Utf8)
        }
        Write-Host "  memoria de Claude: $memDst"
    }
    $userSettings = Join-Path $env:USERPROFILE '.claude\settings.json'
    $srcSettings = Join-Path $tmp 'claude_user_settings.json'
    if ((Test-Path $srcSettings) -and -not (Test-Path $userSettings)) {
        New-Item -ItemType Directory -Path (Split-Path $userSettings) -Force | Out-Null
        Copy-Item $srcSettings $userSettings
    }
    $hostKey = Join-Path $tmp 'nuc_host_key.txt'
    if (Test-Path $hostKey) { $script:NucHostKey = [IO.File]::ReadAllText($hostKey, $Utf8).Trim() }
    if (-not $script:NucIpGiven -and $manifest.nuc_ip) { $script:NucIp = $manifest.nuc_ip }
    Remove-Item $tmp -Recurse -Force
}

function Initialize-Ssh {
    Write-Step 'SSH a la NUC (alias moma-nuc)'
    $sshDir = Join-Path $env:USERPROFILE '.ssh'
    New-Item -ItemType Directory -Path $sshDir -Force | Out-Null
    $key = Join-Path $sshDir 'id_ed25519'
    if (-not (Test-Path $key)) {
        # PowerShell 5.1 no pasa "" a programas nativos: se manda '""' para "sin passphrase".
        $empty = '""'
        if ($PSVersionTable.PSVersion.Major -ge 7) { $empty = '' }
        & ssh-keygen -t ed25519 -f $key -N $empty -C "moma-$env:COMPUTERNAME"
    }
    $config = Join-Path $sshDir 'config'
    $current = ''
    if (Test-Path $config) { $current = [IO.File]::ReadAllText($config, $Utf8) }
    if ($current -notmatch '(?m)^Host moma-nuc\s*$') {
        $block = "`r`nHost moma-nuc`r`n    HostName $script:NucIp`r`n    User $NucUser`r`n" +
                 "    HostKeyAlias moma-nuc`r`n"
        [IO.File]::WriteAllText($config, $current + $block, $Utf8)
        Write-Host "  ~/.ssh/config: Host moma-nuc -> $script:NucIp (si la IP cambia, edita HostName)"
    }
    if ($script:NucHostKey) {
        $known = Join-Path $sshDir 'known_hosts'
        $knownText = ''
        if (Test-Path $known) { $knownText = [IO.File]::ReadAllText($known, $Utf8) }
        if ($knownText -notmatch '(?m)^moma-nuc ') {
            if ($knownText -and -not $knownText.EndsWith("`n")) { $knownText += "`n" }
            [IO.File]::WriteAllText($known, $knownText + "moma-nuc $script:NucHostKey`n", $Utf8)
            Write-Host "  llave del host registrada (debe ser $NucFingerprint)"
        }
    }
}

function Update-Graph {
    if (-not (Test-Path (Join-Path $script:Root 'graphify-out\graph.json')) -and (Test-Cmd 'graphify')) {
        Write-Step 'Generando el grafo del codigo (graphify update .)'
        Push-Location $script:Root
        try { & graphify update . } finally { Pop-Location }
    }
}

function Invoke-Install {
    if (-not $script:Bundle -or -not (Test-Path $script:Bundle)) {
        throw 'Indica el paquete con -Bundle <ruta a moma_bundle.zip> (lo crea -Export)'
    }
    $script:Bundle = (Resolve-Path $script:Bundle).Path
    if (-not $script:Root) { $script:Root = Join-Path $env:USERPROFILE 'MoMa' }
    if (-not $SkipTools) { Install-Tools }
    Initialize-Git
    Sync-Repos
    Restore-Bundle
    Initialize-Ssh
    Update-Graph

    Write-Step 'Siguiente (a mano)'
    Write-Host @"
  1. Abre una terminal NUEVA (para que tome el PATH).
  2. Autoriza tu llave en la NUC (pide la contrasena una vez):
       type `$env:USERPROFILE\.ssh\id_ed25519.pub | ssh moma-nuc "mkdir -p ~/.ssh && cat >> ~/.ssh/authorized_keys"
     y prueba: ssh moma-nuc hostname
  3. Claude Code: cd $script:Root ; claude   (la primera vez pide login)
  4. Pruebas locales:
       cd $script:Root\AMR_master\amr_cell ; py -m pytest test
       cd $script:Root\AMR_master\amr_perception ; py -m pytest test
     Firmware (Git Bash): CC="zig cc" SANITIZE="" bash AMR_LLC/firmware/lib/run_host_tests.sh
  5. Lee AMR_master\docs\contexto_desarrollo.md (reglas para trabajar en paralelo) y
     AMR_master\docs\plan_pruebas_cierre.md (lo que falta).
"@
}

# ----------------------------------------------------------------------------- main

if ($Export -and $Install) { throw 'Usa -Export o -Install, no los dos' }
if ($Export) { Invoke-Export }
elseif ($Install) { Invoke-Install }
elseif ($MyInvocation.InvocationName -ne '.') {
    Get-Help $MyInvocation.MyCommand.Path -Detailed
}
