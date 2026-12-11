# Mở báo cáo bằng Word, cập nhật mục lục, danh mục bảng/hình, số SEQ; lưu .docx và xuất .pdf cùng tên.
#   powershell -ExecutionPolicy Bypass -File update_fields.ps1 [đường_dẫn.docx]
param([string]$Doc = (Join-Path $PSScriptRoot 'Nhom4_PhaoCuuHo_FreeRTOS_STM32F407.docx'))
$Doc = (Resolve-Path $Doc).Path
$word = New-Object -ComObject Word.Application
$word.Visible = $false
$word.DisplayAlerts = 0
try {
    $d = $word.Documents.Open($Doc)
    $d.Fields.Update() | Out-Null          # SEQ trước để số bảng/hình đúng
    foreach ($t in $d.TablesOfContents) { $t.Update() }
    foreach ($t in $d.TablesOfFigures) { $t.Update() }
    $d.Fields.Update() | Out-Null          # PAGEREF sau khi mục lục đã dàn trang
    # Danh mục bảng/hình do Word sinh ra có dạng "Bảng 1 . Tên": bỏ dấu cách trước dấu chấm
    foreach ($t in $d.TablesOfFigures) {
        $f = $t.Range.Find
        $f.ClearFormatting(); $f.Replacement.ClearFormatting()
        $f.Execute('([0-9]) .', $false, $false, $true, $false, $false, $true, 0, $false, '\1.', 2) | Out-Null
    }
    $d.Save()
    $pdf = [IO.Path]::ChangeExtension($Doc, '.pdf')
    $d.ExportAsFixedFormat($pdf, 17)       # 17 = wdExportFormatPDF
    $d.Close()
    "OK: $Doc`nOK: $pdf"
} finally {
    try { $word.Quit() } catch { }   # Word đôi khi đã tự thoát sau khi đóng file
}
