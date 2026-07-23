' LIDAR Studio - inicia o servidor sem janela de console e abre o navegador.
' Duplo clique aqui. Feche a aba do navegador para encerrar (auto-shutdown).
Set fso = CreateObject("Scripting.FileSystemObject")
Set sh  = CreateObject("WScript.Shell")
base = fso.GetParentFolderName(WScript.ScriptFullName)

' localiza pythonw.exe (mesma pasta do python.exe global do Matheus)
pyw = "C:\Python313\pythonw.exe"
If Not fso.FileExists(pyw) Then pyw = "pythonw.exe"

' instância única: se a porta 8000 já responde, só reabre o navegador
Dim jaAtivo : jaAtivo = False
On Error Resume Next
Set http = CreateObject("MSXML2.XMLHTTP")
http.open "GET", "http://localhost:8000/api/status", False
http.send
If http.status = 200 Then jaAtivo = True
On Error Goto 0

If Not jaAtivo Then
  sh.CurrentDirectory = base & "\bridge"
  sh.Run """" & pyw & """ bridge.py", 0, False
  WScript.Sleep 1500
End If

sh.Run "http://localhost:8000/", 1, False
