# Xuất từng slide của file .pptx ra PNG (để xem lại) và xuất PDF cùng tên.
#   powershell -ExecutionPolicy Bypass -File export_slides.ps1 [file.pptx] [thư_mục_png]
param(
    [string]$Pptx = (Join-Path $PSScriptRoot 'Nhom4_Slide_BTL.pptx'),
    [string]$OutDir = (Join-Path $env:TEMP 'slide_png')
)
$Pptx = (Resolve-Path $Pptx).Path
New-Item -ItemType Directory -Force $OutDir | Out-Null
$app = New-Object -ComObject PowerPoint.Application
try {
    $p = $app.Presentations.Open($Pptx, $true, $false, $false)   # chỉ đọc, không hiện cửa sổ
    foreach ($s in $p.Slides) { $s.Export((Join-Path $OutDir ("s{0:D2}.png" -f $s.SlideIndex)), 'PNG', 1600, 900) }
    $p.SaveAs([IO.Path]::ChangeExtension($Pptx, '.pdf'), 32)      # 32 = ppSaveAsPDF
    $p.Close()
    "OK: $OutDir"
} finally {
    try { $app.Quit() } catch { }
}
