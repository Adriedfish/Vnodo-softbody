# Run from project root on the local offline Forge toolchain.
param([string]$Target='validate',[switch]$HeatMap, [string]$ClasspathFile='C:\Beamng\Beamng\.tooling\j-arg-bcgameloop.txt')
$Tests='BcSweepCheck,BcMetalCheck,BamngSnapshotTest,BindingCodecTest,BcParkCheck,BcWallReplay,BcRegression,BcRoadCheck,BcContactCheck,BcGradeCheck,BcRampReplay,BcTerrainCheck,BcLossCheck,BcOptionsCheck,BcPowertrainCheck,BamngT15LinkageTest'.Split(',')
if (!$env:JAVA_HOME) { $env:JAVA_HOME='C:\Beamng\Beamng\.tooling\jdk17\jdk-17.0.21+9' }
$ErrorActionPreference = 'Stop'
$javaBin=Join-Path $env:JAVA_HOME 'bin'
$enc=[Text.Encoding]::GetEncoding(936)
$cp=$enc.GetString([IO.File]::ReadAllBytes($ClasspathFile)).Split([char]10)[2].Trim().Split(';')
$cp[0]="build/$Target"
$cp[1]='src/main/resources'
$cp[3]='build/vettura129-mapped.jar'
$cp[4]='build/vextris016-mapped.jar'
if (!(Test-Path build/createMcpToSrg/output.tsrg)) { throw 'Run gradlew createMcpToSrg before VerifyPhysics' }
$prepare="build/$Target-prepare.args"
[IO.File]::WriteAllLines($prepare,@('-cp',($cp -join ';')),$enc)
& "$javaBin\javac.exe" -proc:none -d build "@$prepare" tools/PrepareVettura.java tools/CheckHooks.java
if ($LASTEXITCODE) { throw 'Cannot compile dependency mapper' }
[IO.File]::WriteAllLines($prepare,@('-cp',('build;'+($cp -join ';'))),$enc)
& "$javaBin\java.exe" "@$prepare" PrepareVettura vettura 1.2.9 libs/vettura-forge-1.20.1-1.2.9.jar $cp[3]
if ($LASTEXITCODE) { throw 'Vettura 1.2.9 mapping failed' }
& "$javaBin\java.exe" "@$prepare" PrepareVettura vextris 0.1.6 libs/vextris-forge-1.20.1-0.1.6.jar $cp[4]
if ($LASTEXITCODE) { throw 'Vextris 0.1.6 mapping failed' }
$argfile="build/$Target.args"

$sources=Get-ChildItem -Recurse -LiteralPath 'src/main/java','src/test/java' -Filter '*.java' | ForEach-Object {$_.FullName.Replace('\','/')}
[IO.File]::WriteAllLines("build/$Target.compile",(@('-proc:none','-encoding','UTF-8','-d',$cp[0],'-cp',($cp -join ';'))+$sources),$enc)
& "$javaBin\javac.exe" "-J-Xmx1100m" "-J-XX:TieredStopAtLevel=1" "-nowarn" "@build/$Target.compile"
if ($LASTEXITCODE) { exit $LASTEXITCODE }
& "$javaBin\java.exe" "@$prepare" CheckHooks $cp[0] libs/vettura-forge-1.20.1-1.2.9.jar libs/vextris-forge-1.20.1-0.1.6.jar
if ($LASTEXITCODE) { throw 'Incompatible Mixin targets' }
[IO.File]::WriteAllLines($argfile,@('-Xmx950m','-Dvnodo.trace=false','-cp',($cp -join ';')),$enc)

function Invoke-VnodoTest([string]$Name,[string]$Log,[string[]]$Flags=@()) {
    & "$javaBin\java.exe" "@$argfile" @Flags "com.bamng.core.$Name" | Tee-Object -FilePath "build/$Target-$Log.log"
    if ($LASTEXITCODE) { throw "$Name failed with $LASTEXITCODE" }
}
foreach ($test in $Tests) { Invoke-VnodoTest $test $test }
& "$javaBin\java.exe" "@$argfile" com.bamng.core.BcPairReplay "build/$Target-pairs.png" | Tee-Object -FilePath "build/$Target-pairs.log"
if ($LASTEXITCODE) { throw "BcPairReplay failed with $LASTEXITCODE" }
Invoke-VnodoTest BcSweepCheck endurance @('-Dvnodo.test.endurance=true')
$soft='-Dvnodo.test.profile=tools/soft.properties'
Invoke-VnodoTest BcWallReplay phase @($soft,'-Dvnodo.test.phase=true')
Invoke-VnodoTest BcWallReplay matrix @($soft,'-Dvnodo.test.matrix=true')
Invoke-VnodoTest BcWallReplay sections @($soft,'-Djava.awt.headless=true',"-Dvnodo.sections=build/$Target-folds.png",'-Dvnodo.test.kmh=140')
Invoke-VnodoTest BcBarrierTest barriers @($soft,'-Djava.awt.headless=true',"-Dvnodo.sheet=build/$Target.png")
Invoke-VnodoTest BcBarrierTest offsets @($soft,'-Djava.awt.headless=true','-Dvnodo.test.offsets=true',"-Dvnodo.sheet=build/$Target-offsets.png")
Invoke-VnodoTest BcBarrierTest suite @($soft,'-Djava.awt.headless=true','-Dvnodo.test.crashSuite=true',"-Dvnodo.sheet=build/$Target-suite.png")
Invoke-VnodoTest BcPowertrainCheck coupled @($soft,'-Dvnodo.test.coupled=true')

if ($HeatMap) {
    & "$javaBin\java.exe" "@$argfile" '-Djava.awt.headless=true' com.bamng.core.BcHeatHistory "build/$Target-heat" | Tee-Object -FilePath "build/$Target-heat.log"
    if ($LASTEXITCODE) { throw "BcHeatHistory failed with $LASTEXITCODE" }
}
