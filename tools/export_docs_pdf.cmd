@echo off
rem Exportiert die Architektur-Dokumentation als PDF nach software-architecture\architektur.pdf
rem Optionen werden weitergegeben, z.B. export_docs_pdf.cmd -KeepHtml
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0export_docs_pdf.ps1" %*
