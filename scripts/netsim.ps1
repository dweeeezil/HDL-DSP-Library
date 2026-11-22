# =============================================================================
# netsim.ps1 -- a block's testbench against its SYNTHESIZED netlist (Vivado
# 2026.1, out of context, write_verilog -mode funcsim), on Windows.
#
# Why: XSim runs the RTL as the standard says; synthesis may not build the
# same thing. On 2026-11-18 lib_svf_eq passed bit-exact in RTL and failed on
# the board: Vivado trimmed a RAM of sign-extended words and lost the sign
# (a negative sample came out +full scale). This run catches that class.
#
# Usage (PowerShell, from the repo root):
#   .\scripts\netsim.ps1             # all targets
#   .\scripts\netsim.ps1 svf_eq      # some, by name
# Each target: build\netsim\<name>, a fresh directory. The block is
# synthesized at its default parameters, so the TB must use those: its
# parameter override on the DUT is removed in a copy (the netlist has none).
# The netlist's global reset (glbl GSR) holds every register for 100 ns;
# the TBs release their own reset later than that. "child exe not found" or
# a synth_design failure with no reason is Windows Defender: rerun.
# =============================================================================
param([Parameter(ValueFromRemainingArguments = $true)][string[]]$Only)

# Continue: in Windows PowerShell 5.1 a native tool's stderr would otherwise
# throw, which ends the script mid-target (the verdicts below decide instead)
$ErrorActionPreference = "Continue"
$root = (Resolve-Path "$PSScriptRoot\..").Path
$rtl  = "$root\rtl"
$eq   = "$root\blocks\svf_eq"
$dyn  = "$root\blocks\dynamics"
$part = "xczu3eg-sfvc784-1-e"

# name = @(block top, block files (synthesized), TB top, TB-side files (simulated as RTL),
#          TB file, the DUT line to replace, its replacement, vector generator or "")
$targets = [ordered]@{
  svf_eq = @("lib_svf_eq", @("$eq\lib_svf_eq_pkg.sv", "$eq\lib_svf_eq.sv"),
             "tb_lib_svf_eq", @("$eq\lib_svf_eq_pkg.sv", "$rtl\coef_flat_reader.sv"),
             "$eq\tb_lib_svf_eq.sv", "lib_svf_eq #(.S (S), .B (B)) dut (", "lib_svf_eq dut (",
             "$root\model\eq_vectors.py")
  dynamics = @("lib_dynamics", @("$dyn\lib_dynamics_pkg.sv", "$dyn\lib_dynamics.sv"),
             "tb_lib_dynamics", @("$dyn\lib_dynamics_pkg.sv", "$rtl\coef_flat_reader.sv", "$rtl\coef_smooth.sv"),
             "$dyn\tb_lib_dynamics.sv", "lib_dynamics #(.S (S)) dut (", "lib_dynamics dut (",
             "$root\model\dyn_vectors.py")
}

$fails = 0
foreach ($name in $targets.Keys) {
  if ($Only -and ($Only -notcontains $name)) { continue }
  $top, $bfiles, $tbtop, $tbfiles, $tb, $old, $new, $gen = $targets[$name]
  $dir = "$root\build\netsim\$name"
  if (Test-Path $dir) { Remove-Item -Recurse -Force $dir }
  New-Item -ItemType Directory -Force $dir | Out-Null
  Push-Location $dir
  try {
    $tcl = @()
    foreach ($f in $bfiles) { $tcl += "read_verilog -sv {$f}" }
    $tcl += "synth_design -top $top -part $part -mode out_of_context"
    $tcl += "write_verilog -force -mode funcsim net.v"
    Set-Content -Encoding ascii synth.tcl $tcl
    vivado -mode batch -nojournal -nolog -source synth.tcl *> synth.log
    if (-not (Test-Path net.v)) { "{0,-12} FAIL (synthesis: see {1}\synth.log)" -f $name, $dir; $fails++; continue }

    $text = [IO.File]::ReadAllText($tb)
    if (-not $text.Contains($old)) { "{0,-12} FAIL (the TB's DUT line not found)" -f $name; $fails++; continue }
    [IO.File]::WriteAllText("$dir\tb_net.sv", $text.Replace($old, $new))
    if ($gen) {
      $g = & python $gen --out $dir 2>&1 | Out-String
      if ($LASTEXITCODE -ne 0) { "{0,-12} FAIL (vectors)`n{1}" -f $name, $g; $fails++; continue }
    }

    $c = (xvlog net.v 2>&1 | Out-String) + (xvlog -sv @tbfiles tb_net.sv 2>&1 | Out-String)
    if ($c -match "ERROR:") { "{0,-12} FAIL (compile)`n{1}" -f $name, $c; $fails++; continue }
    $e = xelab $tbtop glbl -L unisims_ver -s snap -timescale 1ns/1ps 2>&1 | Out-String
    if ($e -match "ERROR:") { "{0,-12} FAIL (elaboration)`n{1}" -f $name, $e; $fails++; continue }
    $run = xsim snap -R 2>&1 | Out-String
    if ($run -match "child exe not found") { $run = xsim snap -R 2>&1 | Out-String }   # Defender: once more
    Set-Content -Encoding ascii run.log $run
    $verdict = ($run -split "`n" | Where-Object { $_ -match "PASS|FAIL" } | Select-Object -Last 1)
    if (-not $verdict) { $verdict = "FAIL (no verdict line)" }
    if ($verdict -notmatch "PASS" -or $verdict -match "FAIL") { $fails++ }
    "{0,-12} {1}" -f $name, ("netlist: " + $verdict.Trim())
  } finally { Pop-Location }
}
""
if ($fails -eq 0) { "ALL PASS" } else { "$fails FAILED"; exit 1 }
