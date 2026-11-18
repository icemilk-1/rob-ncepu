using System;
using System.IO;
using System.Threading.Tasks;
using System.Windows.Forms;
using Microsoft.Web.WebView2.Core;
using Microsoft.Web.WebView2.WinForms;

static class TerminalWindow
{
    [STAThread]
    static int Main(string[] args)
    {
        if (args.Length != 4) return 2;
        bool smoke = args[3] == "smoke";
        int exitCode = 1;
        Application.EnableVisualStyles();
        Application.SetCompatibleTextRenderingDefault(false);
        using (var window = new Form {
            Text = "Lite2 机器狗上位机 · 机载任务终端",
            Width = 1440,
            Height = 940,
            MinimumSize = new System.Drawing.Size(1050, 700),
            StartPosition = FormStartPosition.CenterScreen
        })
        using (var browser = new WebView2 { Dock = DockStyle.Fill })
        {
            window.Controls.Add(browser);
            window.Shown += async (sender, eventArgs) =>
            {
                try
                {
                    var environment = await CoreWebView2Environment.CreateAsync(null, args[1]);
                    await browser.EnsureCoreWebView2Async(environment);
                    if (window.IsDisposed) return;
                    browser.CoreWebView2.ProcessFailed += (s, e) =>
                    {
                        if (e.ProcessFailedKind != CoreWebView2ProcessFailedKind.BrowserProcessExited
                            && e.ProcessFailedKind != CoreWebView2ProcessFailedKind.RenderProcessExited)
                            return;
                        exitCode = 1;
                        WriteError(args[2], "WebView2 进程失败：" + e.ProcessFailedKind);
                        window.Close();
                    };
                    browser.Source = new Uri(args[0]);
                    for (int attempt = 0; attempt < 60 && !window.IsDisposed; attempt++)
                    {
                        var ready = await browser.ExecuteScriptAsync(
                            "Boolean(document.getElementById('map-canvas') && " +
                            "window.__ui?.state?.snapshot?.runtime?.location === 'onboard')");
                        if (ready == "true")
                        {
                            exitCode = 0;
                            if (smoke) window.Close();
                            return;
                        }
                        await Task.Delay(250);
                    }
                    if (!window.IsDisposed)
                        throw new TimeoutException("未在窗口内收到机载任务状态。");
                }
                catch (Exception error)
                {
                    if (window.IsDisposed) return;
                    WriteError(args[2], error.ToString());
                    window.Close();
                }
            };
            window.FormClosing += (sender, eventArgs) =>
            {
                if (!smoke && !File.Exists(args[2])) exitCode = 0;
            };
            Application.Run(window);
        }
        return exitCode;
    }

    static void WriteError(string path, string error)
    {
        try { File.WriteAllText(path, error); }
        catch (IOException) { }
        catch (UnauthorizedAccessException) { }
    }
}
