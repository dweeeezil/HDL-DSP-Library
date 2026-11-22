# =============================================================================
# xsim_regress.ps1 -- every library testbench, with XSim (Vivado 2026.1), on
# Windows. The same runner as FPGAmixer's scripts/xsim_regress.ps1: each TB
# compiled in a FRESH directory, build/xsim_regress/<tb> (a reused xsim.dir
# once made xvlog hang), each step with a time limit.
#
# Usage (PowerShell, from the repo root):
#   .\scripts\xsim_regress.ps1                 # all
#   .\scripts\xsim_regress.ps1 smooth template # some, by target name
# Prints one PASS/FAIL line per TB (the TB's own verdict line) and a summary;
# exits 1 if any TB fails or times out. "child exe not found" is Windows
# Defender blocking the simulator: a tool failure, rerun it (never a verdict).
#
# A new block adds its target here: its package, RTL, binding, the
# primitives it uses, pcm_stream_monitor, its TB.
# =============================================================================
param([Parameter(ValueFromRemainingArguments = $true)][string[]]$Only)

$ErrorActionPreference = "Stop"
$root = (Resolve-Path "$PSScriptRoot\..").Path
$rtl  = "$root\rtl"
$sim  = "$root\sim"
$tpl  = "$root\template"
$eq   = "$root\blocks\svf_eq"
$dyn  = "$root\blocks\dynamics"

# target = @(top module, defines, files)
$targets = [ordered]@{
  coefram  = @("tb_coef_bank_ram", "", @("$rtl\coef_bank_ram.sv","$rtl\coef_flat_reader.sv","$sim\tb_coef_bank_ram.sv"))
  smooth   = @("tb_coef_smooth",   "", @("$rtl\coef_flat_reader.sv","$rtl\coef_smooth.sv","$sim\tb_coef_smooth.sv"))
  template = @("tb_lib_template",  "", @("$tpl\lib_template_pkg.sv","$tpl\lib_template.sv","$tpl\lib_template_regs_axil.sv",
                                         "$rtl\axil_coef_window.sv","$rtl\coef_bank_ram.sv","$rtl\coef_flat_reader.sv",
                                         "$sim\pcm_stream_monitor.sv","$tpl\tb_lib_template.sv"))
  svf_eq   = @("tb_lib_svf_eq",    "", @("$eq\lib_svf_eq_pkg.sv","$eq\lib_svf_eq.sv","$eq\lib_svf_eq_regs_axil.sv",
                                         "$rtl\axil_coef_window.sv","$rtl\coef_bank_ram.sv","$rtl\coef_flat_reader.sv",
                                         "$eq\tb_lib_svf_eq.sv"))
  dynamics = @("tb_lib_dynamics",  "", @("$dyn\lib_dynamics_pkg.sv","$dyn\lib_dynamics.sv","$dyn\lib_dynamics_regs_axil.sv",
                                         "$rtl\axil_coef_window.sv","$rtl\coef_bank_ram.sv","$rtl\coef_flat_reader.sv",
                                         "$rtl\coef_smooth.sv","$dyn\tb_lib_dynamics.sv"))
}

# Before compiling: targets whose TB reads vectors from a reference model
# (model/), generated into the run directory so they always match the model.
$pre = @{
  svf_eq   = @("$root\model\eq_vectors.py")
  dynamics = @("$root\model\dyn_vectors.py")
}

function Invoke-Limited([string]$dir, [scriptblock]$block, [object[]]$argsList, [int]$seconds) {
  $j = Start-Job -ScriptBlock $block -ArgumentList (@($dir) + $argsList)
  if (Wait-Job $j -Timeout $seconds) { $o = Receive-Job $j; Remove-Job $j; return ,$o }
  Stop-Job $j; Remove-Job $j -Force
  Get-Process xvlog, xelab, xsimk -ErrorAction SilentlyContinue | Stop-Process -Force
  return $null
}

$fails = 0
foreach ($name in $targets.Keys) {
  if ($Only -and ($Only -notcontains $name)) { continue }
  $top, $def, $files = $targets[$name]
  $dir = "$root\build\xsim_regress\$name"
  if (Test-Path $dir) { Remove-Item -Recurse -Force $dir }
  New-Item -ItemType Directory -Force $dir | Out-Null
  if ($pre.ContainsKey($name)) {
      $gen = & python $pre[$name][0] --out $dir 2>&1 | Out-String
      if ($LASTEXITCODE -ne 0) { "{0,-12} FAIL (vectors)`n{1}" -f $name, $gen; $fails++; continue }
  }

  $comp = Invoke-Limited $dir {
      param($d, $def, $files)
      Set-Location $d
      $dargs = @(); if ($def) { foreach ($d in $def.Split(" ")) { $dargs += @("-d", $d) } }
      xvlog -sv @dargs @files 2>&1 | Out-String
  } @($def, $files) 180
  if ($null -eq $comp -or $comp -match "ERROR:") {
      "{0,-12} FAIL (compile{1})" -f $name, $(if ($null -eq $comp) {" timed out"} else {""}); $fails++; continue
  }
  $run = Invoke-Limited $dir {
      param($d, $top)
      Set-Location $d
      $e = xelab $top -s snap -timescale 1ns/1ps 2>&1 | Out-String
      if ($e -match "ERROR:") { return "ELAB ERROR`n$e" }
      xsim snap -R 2>&1 | Out-String
  } @($top) 600
  if ($null -eq $run) { "{0,-12} FAIL (timed out)" -f $name; $fails++; continue }
  $verdict = ($run -split "`n" | Where-Object { $_ -match "PASS|FAIL" } | Select-Object -Last 1)
  if ($run -match "ELAB ERROR") { $verdict = "FAIL (elaboration)" }
  if (-not $verdict) { $verdict = "FAIL (no verdict line)" }
  if ($verdict -notmatch "PASS" -or $verdict -match "FAIL") { $fails++ }
  "{0,-12} {1}" -f $name, $verdict.Trim()
}
""
if ($fails -eq 0) { "ALL PASS" } else { "$fails FAILED"; exit 1 }
