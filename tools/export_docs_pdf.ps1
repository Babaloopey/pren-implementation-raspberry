# Exports the architecture documentation (software-architecture/01..12) as one PDF.
#
#   tools\export_docs_pdf.cmd                       # -> software-architecture\architektur.pdf
#   tools\export_docs_pdf.ps1 -Output C:\tmp\a.pdf -KeepHtml
#
# How: pandoc joins the chapters into one HTML page (with table of contents), Edge (or Chrome)
# prints it headless as PDF. That way the SVG diagrams and the Mermaid diagrams look like on GitHub.
# Needs: pandoc (https://pandoc.org), Microsoft Edge or Google Chrome, internet for Mermaid.
param(
    [string]$Output = '',
    [string]$Title = 'Softwarearchitektur PREN Hunde-Roboter',
    [switch]$KeepHtml
)
$ErrorActionPreference = 'Stop'
$docs = Join-Path (Split-Path $PSScriptRoot -Parent) 'software-architecture'
if (-not $Output) { $Output = Join-Path $docs 'architektur.pdf' }
$Output = [System.IO.Path]::GetFullPath($Output)

$pandoc = (Get-Command pandoc -ErrorAction SilentlyContinue).Source
if (-not $pandoc) { throw 'pandoc nicht gefunden. Installieren: winget install --id JohnMacFarlane.Pandoc' }
$browser = @(
    "${env:ProgramFiles(x86)}\Microsoft\Edge\Application\msedge.exe",
    "$env:ProgramFiles\Microsoft\Edge\Application\msedge.exe",
    "$env:ProgramFiles\Google\Chrome\Application\chrome.exe",
    "${env:ProgramFiles(x86)}\Google\Chrome\Application\chrome.exe"
) | Where-Object { Test-Path $_ } | Select-Object -First 1
if (-not $browser) { throw 'Weder Microsoft Edge noch Google Chrome gefunden.' }

# the HTML sits next to the chapters so that images/... resolves
$html = Join-Path $docs 'architektur.html'
$chapters = Get-ChildItem $docs -Filter '*.md' | Where-Object { $_.Name -match '^\d\d_' } | Sort-Object Name
Write-Host "1/2 pandoc: $($chapters.Count) Kapitel -> HTML"
Push-Location $docs
try {
    & $pandoc $chapters.Name --standalone --toc --toc-depth=2 --metadata "title=$Title" --metadata lang=de `
        -H pdf-header.html -o $html
    if ($LASTEXITCODE -ne 0) { throw "pandoc ist fehlgeschlagen (Exit $LASTEXITCODE)" }
} finally { Pop-Location }

Write-Host "2/2 $(Split-Path $browser -Leaf): HTML -> PDF"
if (Test-Path $Output) { Remove-Item $Output }
$profileDir = Join-Path $env:TEMP 'pren-docs-pdf-profile'      # own profile: works while the browser is open
$url = 'file:///' + ($html -replace '\\', '/')
# virtual time budget: give Mermaid time to draw before printing. The browser writes harmless
# messages to stderr; Windows PowerShell 5.1 would treat them as errors under 'Stop'.
$ErrorActionPreference = 'Continue'
& $browser --headless=new --disable-gpu --no-pdf-header-footer --virtual-time-budget=20000 `
    "--user-data-dir=$profileDir" "--print-to-pdf=$Output" $url 2>&1 | Out-Null
$ErrorActionPreference = 'Stop'
if (-not (Test-Path $Output)) { throw 'Kein PDF erzeugt. Mit -KeepHtml die HTML-Datei im Browser pruefen.' }
if (-not $KeepHtml) { Remove-Item $html }
Write-Host ("PDF erstellt: {0} ({1:N0} KB)" -f $Output, ((Get-Item $Output).Length / 1KB))
