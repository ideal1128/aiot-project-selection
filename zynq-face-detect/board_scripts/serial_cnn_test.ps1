# serial_cnn_test.ps1 -- send one tile to the board UART CNN server and verify.
param([string]$Port = 'COM4', [int]$Baud = 115200)
$ErrorActionPreference = 'Stop'
$mem = 'E:\ds_workplace\projects\zynq-face-detect\ref\lab7_reference\mem'
$img = [byte[]](Get-Content "$mem\img.hex" | ForEach-Object { [Convert]::ToByte($_.Trim(), 16) })
if ($img.Length -ne 9216) { throw "bad img length $($img.Length)" }
$goldLines = Get-Content "$mem\golden.hex" | Where-Object { $_.Trim() }
$gold = @()
foreach ($l in $goldLines) { $gold += [Convert]::ToUInt64($l.Trim(), 16) }

$magic = 0x46414345
$seq = 7
$hdr = [BitConverter]::GetBytes([uint32]$magic) + [BitConverter]::GetBytes([uint32]$seq) +
       [BitConverter]::GetBytes([uint16]1) + [BitConverter]::GetBytes([uint16]0)

$sp = New-Object System.IO.Ports.SerialPort $Port, $Baud, 'None', 8, 'One'
$sp.ReadTimeout = 3000
$sp.WriteTimeout = 5000
$sp.Open()
Start-Sleep -Milliseconds 300
$sp.DiscardInBuffer()
$sp.Write($hdr, 0, $hdr.Length)
$sp.Write($img, 0, $img.Length)
$t0 = [Diagnostics.Stopwatch]::StartNew()

function Read-Exact([int]$n) {
    $buf = New-Object byte[] $n
    $got = 0
    while ($got -lt $n) {
        $got += $sp.Read($buf, $got, $n - $got)
    }
    return $buf
}
$rh = Read-Exact 16
$rmagic = [BitConverter]::ToUInt32($rh, 0)
$rseq = [BitConverter]::ToUInt32($rh, 4)
$rn = [BitConverter]::ToUInt16($rh, 8)
$status = [BitConverter]::ToUInt16($rh, 10)
$tus = [BitConverter]::ToUInt32($rh, 12)
$raw = Read-Exact 288
$t1 = $t0.ElapsedMilliseconds
Write-Output ("RSP magic=0x{0:x8} seq={1} n={2} status={3} t_us={4} wall_ms={5}" -f $rmagic,$rseq,$rn,$status,$tus,$t1)
$bad = 0
for ($i = 0; $i -lt 36; $i++) {
    $lo = [BitConverter]::ToUInt32($raw, $i * 8)
    $hi = [byte]$raw[$i * 8 + 4]
    $packed = [uint64]$lo -bor ([uint64]$hi -shl 32)
    $ref = $gold[$i] -band [uint64]0xFFFFFFFFFF
    if ($packed -ne $ref) {
        $bad++
        if ($bad -le 6) { Write-Output ("MISMATCH {0} got={1:x10} ref={2:x10}" -f $i,$packed,$ref) }
    }
}
Write-Output ("MATCH {0}/36 bad={1}" -f (36 - $bad), $bad)
$sp.Close()
