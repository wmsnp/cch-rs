param([switch]$EnableOpenMP)

$ErrorActionPreference = "Stop"

$SourceDir = $PSScriptRoot
$BuildDir = Join-Path $SourceDir "build"
$Binary = Join-Path $BuildDir "routingkit_cch_bench.exe"

New-Item -ItemType Directory -Force -Path $BuildDir | Out-Null

$IncludeDir = Join-Path $SourceDir "vendor\include"
$SrcDir = Join-Path $SourceDir "vendor\src"
$MetisIncludeDir = Join-Path $SourceDir "vendor\metis\include"
$MetisLib = Join-Path $SourceDir "vendor\metis\lib\metis.lib"

$Sources = @(
    (Join-Path $SourceDir "src\routingkit_cch_bench.cpp"),
    (Join-Path $SrcDir "bit_select.cpp"),
    (Join-Path $SrcDir "bit_vector.cpp"),
    (Join-Path $SrcDir "contraction_hierarchy.cpp"),
    (Join-Path $SrcDir "customizable_contraction_hierarchy.cpp"),
    (Join-Path $SrcDir "graph_util.cpp"),
    (Join-Path $SrcDir "id_mapper.cpp"),
    (Join-Path $SrcDir "timer.cpp")
)

$Arg = @(
    "-std=c++17",
    "-O3",
    "-DNDEBUG",
    "-DIDXTYPEWIDTH=32",
    "-DREALTYPEWIDTH=32",
    "-I", $IncludeDir,
    "-I", $SrcDir,
    "-I", $MetisIncludeDir,
    "-o", $Binary
)
if ($EnableOpenMP)
{
    $Arg += "-fopenmp"
}
$Arg += $Sources
$Arg += $MetisLib

& clang++ @Arg
if ($LASTEXITCODE -ne 0)
{
    throw "Benchmark build failed with exit code $LASTEXITCODE"
}

Write-Host "Built benchmark: $Binary"
