param(
  [string]$Title = "Racecar 助手",
  [string]$Msg   = "需要你看一眼车",
  [switch]$Critical
)
# 在 PC 上弹提醒：响铃 + Windows 通知（-Critical 时用置顶弹窗，必须点掉）
for ($i = 0; $i -lt 3; $i++) {
  [console]::beep(880, 220)
  Start-Sleep -Milliseconds 120
}

if ($Critical) {
  Add-Type -AssemblyName System.Windows.Forms
  Add-Type -AssemblyName System.Drawing
  $f = New-Object System.Windows.Forms.Form
  $f.Text = $Title
  $f.TopMost = $true
  $f.Width = 460; $f.Height = 220
  $f.StartPosition = 'CenterScreen'
  $lbl = New-Object System.Windows.Forms.Label
  $lbl.Text = $Msg
  $lbl.Font = New-Object System.Drawing.Font("Microsoft YaHei", 11)
  $lbl.AutoSize = $false
  $lbl.Dock = 'Fill'
  $lbl.TextAlign = 'MiddleCenter'
  $f.Controls.Add($lbl)
  $btn = New-Object System.Windows.Forms.Button
  $btn.Text = "知道了"
  $btn.Dock = 'Bottom'
  $btn.Height = 44
  $btn.Add_Click({ $f.Close() })
  $f.Controls.Add($btn)
  [console]::beep(1180, 400)
  [void]$f.ShowDialog()
  exit 0
}

# 普通通知：WinRT toast（Win10/11）
try {
  [Windows.UI.Notifications.ToastNotificationManager, Windows.UI.Notifications, ContentType=WindowsRuntime] | Out-Null
  $t = [Windows.UI.Notifications.ToastNotificationManager]::GetTemplateContent(
        [Windows.UI.Notifications.ToastTemplateType]::ToastText02)
  $nodes = $t.GetElementsByTagName("text")
  $nodes.Item(0).AppendChild($t.CreateTextNode($Title)) | Out-Null
  $nodes.Item(1).AppendChild($t.CreateTextNode($Msg)) | Out-Null
  $toast = [Windows.UI.Notifications.ToastNotification]::new($t)
  [Windows.UI.Notifications.ToastNotificationManager]::CreateToastNotifier("Racecar").Show($toast)
  Write-Output "toast-sent"
} catch {
  Write-Output ("toast-failed: " + $_.Exception.Message)
}
