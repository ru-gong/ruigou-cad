param([string]$Root = (Split-Path -Parent $PSScriptRoot), [switch]$Strict)
$ErrorActionPreference = 'Stop'
# Skip comments and character literals. Match multiline raw strings with their delimiter.
$token = [regex]'(?s)//[^\r\n]*|/\*.*?\*/|R"(?<delimiter>[^\s()\\]{0,16})\((?<raw>.*?)\)\k<delimiter>"|"(?<literal>(?:[^"\\]|\\.)*)"|\x27(?:[^\x27\\\r\n]|\\.)*\x27'
$allowed = Get-Content -Encoding UTF8 -LiteralPath (Join-Path $PSScriptRoot 'brand-allowlist.txt') |
    Where-Object { $_.Trim() -and !$_.TrimStart().StartsWith('#') }
$strip = [regex]($allowed -join '|')
$pattern = '(?<![a-zA-Z0-9_])(UG|NX)(?![a-zA-Z0-9_])|UGNX|NX ?STUDIO|NX Studio|(?i:Siemens|Unigraphics|Teamcenter|西门子)'
if ($Strict) { $pattern += '|WAVE' }
$forbidden = [regex]$pattern
$count = 0
foreach ($directory in 'src','include','apps') {
    foreach ($file in Get-ChildItem -LiteralPath (Join-Path $Root $directory) -Recurse -File) {
        if ($file.Name -notmatch '\.(cpp|h|rc\.in)$') { continue }
        $source = [IO.File]::ReadAllText($file.FullName, [Text.Encoding]::UTF8)
        foreach ($match in $token.Matches($source)) {
            $value = $match.Groups['literal']
            if (!$value.Success) { $value = $match.Groups['raw'] }
            if (!$value.Success) { continue }
            if ($forbidden.IsMatch($strip.Replace($value.Value, ''))) {
                $line = 1 + ([regex]::Matches($source.Substring(0, $value.Index), '\n')).Count
                Write-Output ('{0}:{1}: {2}' -f $file.FullName, $line, $value.Value.Trim())
                $count++
            }
        }
    }
}
Write-Output "brand gate: $count violations"
if ($count) { exit 1 }
