param([string]$Baseline='out/aplus/baseline.exe', [string]$Candidate='build/Release/delivery.exe')
$ErrorActionPreference='Stop'
$repoRoot=(Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
Push-Location $repoRoot
try {
    $baseExe=(Resolve-Path $Baseline).Path
    $newExe=(Resolve-Path $Candidate).Path
    $dest=Join-Path $repoRoot 'out/aplus/regression'
    New-Item -ItemType Directory -Force $dest | Out-Null
    Add-Type -TypeDefinition @'
using System;
using System.IO;
using System.Collections.Generic;
public static class AplusCsv {
  public static void Compare(string a, string b, bool upstreamOnly) {
    string[] aa=File.ReadAllLines(a), bb=File.ReadAllLines(b);
    if(aa.Length!=bb.Length || aa[0]!=bb[0]) throw new Exception("CSV shape differs: "+b);
    var columns=new List<int>(); var header=aa[0].Split(',');
    for(int i=0;i<header.Length;i++)
      if(!header[i].StartsWith("stain.") && !header[i].StartsWith("splash.")) columns.Add(i);
    for(int row=1;row<aa.Length;row++) {
      if(aa[row]==bb[row]) continue;
      if(!upstreamOnly) throw new Exception("Legacy mismatch row "+row+": "+b);
      var av=aa[row].Split(','); var bv=bb[row].Split(',');
      foreach(int col in columns) if(av[col]!=bv[col])
        throw new Exception("Upstream mismatch row "+row+" column "+header[col]+": "+b);
    }
  }
}
'@
    $count=0
    foreach($replay in (Get-ChildItem tests/replays/*.txt | Sort-Object Name)) {
        $name=$replay.BaseName
        $header=Get-Content $replay.FullName | Where-Object {$_ -match '^\{.*"format"'} | Select-Object -First 1 | ConvertFrom-Json
        if(!$header.scene) {throw "Missing scene in $name"}
        $common=@('--scene',$header.scene,'--replay',$replay.FullName,'--fast','--hidden')
        if($name -match '^city_(ride|crash_40|push_walk|clutter_)' -or $name -match '^city_swarm_') {
            $common+=@('--set','cars.enabled=0')
        }
        if($name -match '^city_clutter_(barrier|light|push|squeeze)$|^city_crash_20$|^delivery_(full|next|detour)$') {
            $common+=@('--set','swarm.enabled=0')
        }
        if($name -match '^city_swarm_') {$common+=@('--set','swarm.prob=1','--set','swarm.cooldown_s=0')}
        foreach($mode in @('base','legacy','aplus')) {
            $runArgs=$common+@('--log',"$dest/$name-$mode.csv")
            $exe=$newExe
            if($mode -eq 'base') {$exe=$baseExe}
            if($mode -eq 'legacy') {$runArgs+=@('--set','splash.aplus=0','--set','splash.ssfr=0')}
            & $exe @runArgs *> "$dest/$name-$mode.log"
            if($LASTEXITCODE -ne 0) {throw "$name $mode exit=$LASTEXITCODE"}
            if(Select-String -Path "$dest/$name-$mode.log" -Pattern '\[SHADER ERROR\]|\[GL ERROR\]|\[FATAL\]' -Quiet) {
                throw "GL/shader failure: $name $mode"
            }
        }
        [AplusCsv]::Compare("$dest/$name-base.csv","$dest/$name-legacy.csv",$false)
        [AplusCsv]::Compare("$dest/$name-base.csv","$dest/$name-aplus.csv",$true)
        $count++
        Write-Output "$count PASS $name : legacy identical; upstream identical"
    }
    Write-Output "PASS $count replays / $($count*3) runs"
} finally { Pop-Location }
