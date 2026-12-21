using System;
using System.Drawing;
using System.IO;
using System.IO.Ports;
using System.Text;
using System.Text.RegularExpressions;
using System.Windows.Forms;

namespace TempHumidityMonitor
{
    public class MainForm : Form
    {
        private readonly Color ColBg = Color.FromArgb(10, 24, 48);
        private readonly Color ColHeader = Color.FromArgb(6, 26, 69);
        private readonly Color ColNav = Color.FromArgb(14, 37, 74);
        private readonly Color ColCard = Color.FromArgb(18, 48, 92);
        private readonly Color ColAccent = Color.FromArgb(84, 215, 255);
        private readonly Color ColText = Color.FromArgb(242, 247, 255);
        private readonly Color ColMuted = Color.FromArgb(159, 183, 220);
        private readonly Color ColGreen = Color.FromArgb(89, 227, 138);
        private readonly Color ColYellow = Color.FromArgb(255, 211, 77);
        private readonly Color ColRed = Color.FromArgb(255, 107, 107);

        private SerialPort sp;
        private StringBuilder rxBuf = new StringBuilder();
        private DateTime lastRx = DateTime.MinValue;
        private System.Windows.Forms.Timer uiTimer;

        // Monitor page controls
        private Panel pageMonitor;
        private Panel pageSettings;
        private ComboBox cbPort;
        private ComboBox cbBaud;
        private Button btnConnect;
        private Label lblConn;
        private Label lblTemp;
        private Label lblHumi;
        private Label lblRun;
        private Label lblPage;
        private Label lblDht;
        private Label lblStateLine;
        private Label lblIdentity;
        private RichTextBox txtLog;

        // Settings page controls
        private TextBox txtName;
        private TextBox txtId;
        private TextBox txtMajor;
        private NumericUpDown numTempMax;
        private NumericUpDown numHumiMax;
        private Label lblSaved;

        // Displayed values
        private double tempVal = double.NaN;
        private double humiVal = double.NaN;
        private int runSeconds;
        private string curPage = "P1";
        private string curLed = "OFF";
        private string curBeep = "OFF";
        private string dhtState = "等待数据";
        private string studentName = "贺宏宇";
        private string studentId = "249051191034";
        private string studentMajor = "应用物理学";
        private double tempMax = 35.0;
        private double humiMax = 80.0;

        private string ConfigPath
        {
            get { return Path.Combine(Application.StartupPath, "config.ini"); }
        }

        public MainForm()
        {
            LoadConfig();
            BuildUi();
            uiTimer = new System.Windows.Forms.Timer();
            uiTimer.Interval = 500;
            uiTimer.Tick += delegate { RefreshUi(); };
            uiTimer.Start();
        }

        private void BuildUi()
        {
            Text = "STM32 温湿度监控上位机";
            ClientSize = new Size(960, 680);
            MinimumSize = new Size(960, 680);
            MaximumSize = new Size(960, 680);
            BackColor = ColBg;
            Font = new Font("Microsoft YaHei UI", 10F, FontStyle.Regular);
            StartPosition = FormStartPosition.CenterScreen;
            FormClosing += delegate { CloseSerial(); };

            // Header
            Panel header = new Panel();
            header.Dock = DockStyle.Top;
            header.Height = 76;
            header.BackColor = ColHeader;
            Controls.Add(header);

            Label title = new Label();
            title.Text = "STM32 温湿度监控上位机";
            title.Font = new Font("Microsoft YaHei UI", 20F, FontStyle.Bold);
            title.ForeColor = ColText;
            title.AutoSize = true;
            title.Location = new Point(24, 12);
            header.Controls.Add(title);

            Label subtitle = new Label();
            subtitle.Text = "FreeRTOS  |  DHT11  |  STemWin 双页面  |  UART 115200";
            subtitle.Font = new Font("Microsoft YaHei UI", 9.5F);
            subtitle.ForeColor = ColMuted;
            subtitle.AutoSize = true;
            subtitle.Location = new Point(27, 48);
            header.Controls.Add(subtitle);

            Label badge = new Label();
            badge.Text = "课程设计 · 温湿度屏幕显示与 Windows 界面开发";
            badge.Font = new Font("Microsoft YaHei UI", 9.5F);
            badge.ForeColor = ColAccent;
            badge.AutoSize = true;
            badge.Location = new Point(650, 28);
            header.Controls.Add(badge);

            // Left navigation
            Panel nav = new Panel();
            nav.Dock = DockStyle.Left;
            nav.Width = 170;
            nav.BackColor = ColNav;
            Controls.Add(nav);
            nav.BringToFront();

            Button btnNavMonitor = MakeButton("温度监测", 18, 26, 134, 44);
            btnNavMonitor.Click += delegate { ShowPage(0); };
            nav.Controls.Add(btnNavMonitor);

            Button btnNavSettings = MakeButton("参数设置", 18, 82, 134, 44);
            btnNavSettings.Click += delegate { ShowPage(1); };
            nav.Controls.Add(btnNavSettings);

            Label navFoot = new Label();
            navFoot.Text = "五个 FreeRTOS 任务\n持续运行：\n按键 / LED / 蜂鸣器\n串口 / DHT11 / GUI";
            navFoot.ForeColor = ColMuted;
            navFoot.Font = new Font("Microsoft YaHei UI", 9F);
            navFoot.AutoSize = true;
            navFoot.Location = new Point(18, 465);
            nav.Controls.Add(navFoot);

            // Content host
            Panel host = new Panel();
            host.Dock = DockStyle.Fill;
            host.BackColor = ColBg;
            Controls.Add(host);
            host.BringToFront();

            pageMonitor = BuildMonitorPage();
            pageMonitor.Dock = DockStyle.Fill;
            host.Controls.Add(pageMonitor);

            pageSettings = BuildSettingsPage();
            pageSettings.Dock = DockStyle.Fill;
            pageSettings.Visible = false;
            host.Controls.Add(pageSettings);

            ShowPage(0);
            UpdateIdentityLabels();
        }

        private Button MakeButton(string text, int x, int y, int w, int h)
        {
            Button b = new Button();
            b.Text = text;
            b.Location = new Point(x, y);
            b.Size = new Size(w, h);
            b.FlatStyle = FlatStyle.Flat;
            b.FlatAppearance.BorderSize = 0;
            b.BackColor = Color.FromArgb(27, 75, 143);
            b.ForeColor = ColText;
            b.Font = new Font("Microsoft YaHei UI", 9.5F, FontStyle.Bold);
            b.Cursor = Cursors.Hand;
            return b;
        }

        private Panel MakeCard(string title, int x, int y, int w, int h)
        {
            Panel p = new Panel();
            p.Location = new Point(x, y);
            p.Size = new Size(w, h);
            p.BackColor = ColCard;
            p.Padding = new Padding(16);

            Label t = new Label();
            t.Text = title;
            t.ForeColor = ColAccent;
            t.Font = new Font("Microsoft YaHei UI", 10F, FontStyle.Bold);
            t.AutoSize = true;
            t.Location = new Point(16, 12);
            p.Controls.Add(t);
            return p;
        }

        private Panel BuildMonitorPage()
        {
            Panel page = new Panel();
            page.BackColor = ColBg;

            // Connection bar
            Panel conn = new Panel();
            conn.Location = new Point(18, 14);
            conn.Size = new Size(754, 56);
            conn.BackColor = ColCard;
            page.Controls.Add(conn);

            Label lp = new Label();
            lp.Text = "串口";
            lp.ForeColor = ColMuted;
            lp.AutoSize = true;
            lp.Location = new Point(14, 18);
            conn.Controls.Add(lp);

            cbPort = new ComboBox();
            cbPort.DropDownStyle = ComboBoxStyle.DropDownList;
            cbPort.Location = new Point(58, 14);
            cbPort.Width = 96;
            string[] ports = SerialPort.GetPortNames();
            cbPort.Items.AddRange(ports);
            if (ports.Length == 0) cbPort.Items.Add("COM3");
            cbPort.SelectedIndex = 0;
            for (int i = 0; i < cbPort.Items.Count; i++)
            {
                if (string.Equals(cbPort.Items[i].ToString(), "COM3", StringComparison.OrdinalIgnoreCase))
                    cbPort.SelectedIndex = i;
            }
            conn.Controls.Add(cbPort);

            cbBaud = new ComboBox();
            cbBaud.DropDownStyle = ComboBoxStyle.DropDownList;
            cbBaud.Items.AddRange(new object[] { "115200", "9600" });
            cbBaud.SelectedIndex = 0;
            cbBaud.Location = new Point(164, 14);
            cbBaud.Width = 90;
            conn.Controls.Add(cbBaud);

            btnConnect = MakeButton("打开串口", 268, 10, 108, 36);
            btnConnect.Click += delegate { ToggleSerial(); };
            conn.Controls.Add(btnConnect);

            lblConn = new Label();
            lblConn.Text = "未连接";
            lblConn.ForeColor = ColMuted;
            lblConn.AutoSize = true;
            lblConn.Location = new Point(390, 18);
            conn.Controls.Add(lblConn);

            Label tip = new Label();
            tip.Text = "选择 COM3，115200 8N1";
            tip.ForeColor = ColMuted;
            tip.AutoSize = true;
            tip.Location = new Point(560, 18);
            conn.Controls.Add(tip);

            // Temperature card
            Panel cardT = MakeCard("温 度  TEMPERATURE", 18, 84, 371, 136);
            page.Controls.Add(cardT);
            lblTemp = new Label();
            lblTemp.Text = "--.- °C";
            lblTemp.ForeColor = ColYellow;
            lblTemp.Font = new Font("Microsoft YaHei UI", 34F, FontStyle.Bold);
            lblTemp.AutoSize = true;
            lblTemp.Location = new Point(16, 46);
            cardT.Controls.Add(lblTemp);

            // Humidity card
            Panel cardH = MakeCard("湿 度  HUMIDITY", 401, 84, 371, 136);
            page.Controls.Add(cardH);
            lblHumi = new Label();
            lblHumi.Text = "--.- %RH";
            lblHumi.ForeColor = ColAccent;
            lblHumi.Font = new Font("Microsoft YaHei UI", 34F, FontStyle.Bold);
            lblHumi.AutoSize = true;
            lblHumi.Location = new Point(16, 46);
            cardH.Controls.Add(lblHumi);

            // Running time card
            Panel cardR = MakeCard("运 行 时 间  RUN TIME", 18, 232, 371, 104);
            page.Controls.Add(cardR);
            lblRun = new Label();
            lblRun.Text = "0 s";
            lblRun.ForeColor = ColText;
            lblRun.Font = new Font("Microsoft YaHei UI", 26F, FontStyle.Bold);
            lblRun.AutoSize = true;
            lblRun.Location = new Point(16, 44);
            cardR.Controls.Add(lblRun);

            // Device state card
            Panel cardS = MakeCard("设 备 状 态  DEVICE", 401, 232, 371, 104);
            page.Controls.Add(cardS);
            lblDht = new Label();
            lblDht.Text = "DHT11：等待数据";
            lblDht.ForeColor = ColYellow;
            lblDht.Font = new Font("Microsoft YaHei UI", 10F, FontStyle.Bold);
            lblDht.AutoSize = true;
            lblDht.Location = new Point(16, 40);
            cardS.Controls.Add(lblDht);

            lblStateLine = new Label();
            lblStateLine.Text = "页面：P1     LED：OFF     蜂鸣器：OFF";
            lblStateLine.ForeColor = ColText;
            lblStateLine.Font = new Font("Microsoft YaHei UI", 9.5F);
            lblStateLine.AutoSize = true;
            lblStateLine.Location = new Point(16, 68);
            cardS.Controls.Add(lblStateLine);

            lblPage = new Label();
            lblPage.Visible = false;

            // Control buttons
            string[] btnText = { "红灯闪烁", "绿灯闪烁", "蓝灯闪烁", "蜂鸣器", "切换屏幕", "全部关闭" };
            string[] btnCmd = { "1", "2", "3", "4", "p", "0" };
            for (int i = 0; i < btnText.Length; i++)
            {
                Button b = MakeButton(btnText[i], 18 + i * 126, 350, 118, 38);
                string cmdToSend = btnCmd[i];
                b.Click += delegate { SendCommand(cmdToSend); };
                page.Controls.Add(b);
            }

            // Raw log
            Label logLabel = new Label();
            logLabel.Text = "串口接收日志";
            logLabel.ForeColor = ColMuted;
            logLabel.AutoSize = true;
            logLabel.Location = new Point(20, 400);
            page.Controls.Add(logLabel);

            txtLog = new RichTextBox();
            txtLog.Location = new Point(18, 424);
            txtLog.Size = new Size(754, 94);
            txtLog.BackColor = Color.FromArgb(7, 19, 39);
            txtLog.ForeColor = Color.FromArgb(190, 214, 240);
            txtLog.BorderStyle = BorderStyle.None;
            txtLog.Font = new Font("Consolas", 9F);
            txtLog.ReadOnly = true;
            page.Controls.Add(txtLog);

            lblIdentity = new Label();
            lblIdentity.Text = "";
            lblIdentity.ForeColor = ColAccent;
            lblIdentity.AutoSize = true;
            lblIdentity.Location = new Point(20, 530);
            page.Controls.Add(lblIdentity);

            Label own = new Label();
            own.Text = "姓名 / 学号 / 专业在“参数设置”中修改，保存后显示在这里与单片机 P2 页面配套。";
            own.ForeColor = ColMuted;
            own.Font = new Font("Microsoft YaHei UI", 9F);
            own.AutoSize = true;
            own.Location = new Point(20, 554);
            page.Controls.Add(own);

            return page;
        }

        private Panel BuildSettingsPage()
        {
            Panel page = new Panel();
            page.BackColor = ColBg;

            Panel card = new Panel();
            card.Location = new Point(18, 20);
            card.Size = new Size(754, 460);
            card.BackColor = ColCard;
            page.Controls.Add(card);

            Label head = new Label();
            head.Text = "个人与报警参数设置";
            head.ForeColor = ColAccent;
            head.Font = new Font("Microsoft YaHei UI", 15F, FontStyle.Bold);
            head.AutoSize = true;
            head.Location = new Point(24, 20);
            card.Controls.Add(head);

            AddSettingRow(card, "姓    名", 90, out txtName);
            AddSettingRow(card, "学    号", 142, out txtId);
            AddSettingRow(card, "专    业", 194, out txtMajor);

            Label l1 = new Label();
            l1.Text = "温度上限 (°C)";
            l1.ForeColor = ColMuted;
            l1.AutoSize = true;
            l1.Location = new Point(28, 252);
            card.Controls.Add(l1);
            numTempMax = new NumericUpDown();
            numTempMax.Minimum = -20;
            numTempMax.Maximum = 80;
            numTempMax.DecimalPlaces = 1;
            numTempMax.Increment = 0.5M;
            numTempMax.Location = new Point(190, 248);
            numTempMax.Width = 160;
            numTempMax.BackColor = Color.FromArgb(8, 25, 52);
            numTempMax.ForeColor = ColText;
            card.Controls.Add(numTempMax);

            Label l2 = new Label();
            l2.Text = "湿度上限 (%RH)";
            l2.ForeColor = ColMuted;
            l2.AutoSize = true;
            l2.Location = new Point(28, 304);
            card.Controls.Add(l2);
            numHumiMax = new NumericUpDown();
            numHumiMax.Minimum = 0;
            numHumiMax.Maximum = 100;
            numHumiMax.DecimalPlaces = 1;
            numHumiMax.Increment = 1M;
            numHumiMax.Location = new Point(190, 300);
            numHumiMax.Width = 160;
            numHumiMax.BackColor = Color.FromArgb(8, 25, 52);
            numHumiMax.ForeColor = ColText;
            card.Controls.Add(numHumiMax);

            Button btnSave = MakeButton("保存设置", 190, 360, 140, 42);
            btnSave.Click += delegate { SaveSettingsFromUi(); };
            card.Controls.Add(btnSave);

            lblSaved = new Label();
            lblSaved.Text = "";
            lblSaved.ForeColor = ColGreen;
            lblSaved.AutoSize = true;
            lblSaved.Location = new Point(348, 370);
            card.Controls.Add(lblSaved);

            Label note = new Label();
            note.Text = "说明：保存后写入程序目录下 config.ini，温度监测页面底部同步更新；\n温度或湿度超过上限时，数值卡片会变红提醒。";
            note.ForeColor = ColMuted;
            note.Font = new Font("Microsoft YaHei UI", 9.5F);
            note.AutoSize = true;
            note.Location = new Point(28, 414);
            card.Controls.Add(note);

            // load current values
            txtName.Text = studentName;
            txtId.Text = studentId;
            txtMajor.Text = studentMajor;
            numTempMax.Value = Clamp((decimal)tempMax, numTempMax.Minimum, numTempMax.Maximum);
            numHumiMax.Value = Clamp((decimal)humiMax, numHumiMax.Minimum, numHumiMax.Maximum);

            return page;
        }

        private void AddSettingRow(Panel parent, string label, int y, out TextBox box)
        {
            Label l = new Label();
            l.Text = label;
            l.ForeColor = ColMuted;
            l.AutoSize = true;
            l.Location = new Point(28, y + 4);
            parent.Controls.Add(l);

            box = new TextBox();
            box.Location = new Point(190, y);
            box.Width = 360;
            box.BackColor = Color.FromArgb(8, 25, 52);
            box.ForeColor = ColText;
            box.BorderStyle = BorderStyle.FixedSingle;
            box.Font = new Font("Microsoft YaHei UI", 11F);
            parent.Controls.Add(box);
        }

        private decimal Clamp(decimal v, decimal min, decimal max)
        {
            if (v < min) return min;
            if (v > max) return max;
            return v;
        }

        private void ShowPage(int idx)
        {
            pageMonitor.Visible = (idx == 0);
            pageSettings.Visible = (idx == 1);
        }

        private void ToggleSerial()
        {
            if (sp != null && sp.IsOpen)
            {
                CloseSerial();
                return;
            }
            try
            {
                string port = cbPort.Text;
                int baud = int.Parse(cbBaud.Text);
                sp = new SerialPort(port, baud, Parity.None, 8, StopBits.One);
                sp.Encoding = Encoding.ASCII;
                sp.DataReceived += OnSerialData;
                sp.Open();
                rxBuf.Length = 0;
                btnConnect.Text = "关闭串口";
                btnConnect.BackColor = Color.FromArgb(173, 56, 56);
                lblConn.Text = "已连接 " + port + " @ " + baud;
                lblConn.ForeColor = ColGreen;
                dhtState = "等待数据";
                AppendLog("已打开 " + port + "，等待单片机数据...");
            }
            catch (Exception ex)
            {
                MessageBox.Show("打开串口失败：" + ex.Message, "串口错误",
                    MessageBoxButtons.OK, MessageBoxIcon.Error);
                if (sp != null)
                {
                    try { sp.Dispose(); } catch { }
                    sp = null;
                }
            }
        }

        private void CloseSerial()
        {
            if (sp != null)
            {
                try
                {
                    sp.DataReceived -= OnSerialData;
                    if (sp.IsOpen) sp.Close();
                    sp.Dispose();
                }
                catch { }
                sp = null;
            }
            if (btnConnect != null)
            {
                btnConnect.Text = "打开串口";
                btnConnect.BackColor = Color.FromArgb(27, 75, 143);
                lblConn.Text = "未连接";
                lblConn.ForeColor = ColMuted;
            }
        }

        private void SendCommand(string cmd)
        {
            if (sp == null || !sp.IsOpen)
            {
                MessageBox.Show("请先打开串口。", "提示", MessageBoxButtons.OK, MessageBoxIcon.Information);
                return;
            }
            try
            {
                sp.Write(cmd + "\r\n");
                AppendLog(">> " + cmd);
            }
            catch (Exception ex)
            {
                AppendLog("发送失败：" + ex.Message);
            }
        }

        private void OnSerialData(object sender, SerialDataReceivedEventArgs e)
        {
            try
            {
                if (sp == null || !sp.IsOpen) return;
                string chunk = sp.ReadExisting();
                if (string.IsNullOrEmpty(chunk)) return;
                lock (rxBuf)
                {
                    rxBuf.Append(chunk);
                    int nl;
                    while ((nl = rxBuf.ToString().IndexOf('\n')) >= 0)
                    {
                        string line = rxBuf.ToString(0, nl).TrimEnd('\r');
                        rxBuf.Remove(0, nl + 1);
                        string lineCopy = line;
                        BeginInvoke(new Action<string>(HandleLine), lineCopy);
                    }
                    if (rxBuf.Length > 2048) rxBuf.Remove(0, rxBuf.Length - 1024);
                }
            }
            catch { }
        }

        private void HandleLine(string line)
        {
            if (line.Length == 0) return;
            lastRx = DateTime.Now;
            AppendLog(line);

            Match m = Regex.Match(line, @"TEMP=(-?\d+(?:\.\d+)?)C\s+HUMI=(\d+(?:\.\d+)?)%RH");
            if (m.Success)
            {
                tempVal = double.Parse(m.Groups[1].Value, System.Globalization.CultureInfo.InvariantCulture);
                humiVal = double.Parse(m.Groups[2].Value, System.Globalization.CultureInfo.InvariantCulture);
                dhtState = "在线";
            }
            if (line.StartsWith("DHT11: ERR") || line.Contains("ERR CHECKSUM") || line.Contains("ERR TIMEOUT") || line.Contains("ERR NO_RESPONSE"))
            {
                dhtState = "读取错误";
            }
            if (line.StartsWith("DHT11: NOT READ"))
            {
                dhtState = "等待首次读取";
            }

            m = Regex.Match(line, @"RUN=(\d+)s,PAGE=P(\d),LED=(\w+),BEEP=(\w+)");
            if (m.Success)
            {
                runSeconds = int.Parse(m.Groups[1].Value);
                curPage = "P" + m.Groups[2].Value;
                curLed = m.Groups[3].Value;
                curBeep = m.Groups[4].Value;
            }
            m = Regex.Match(line, @"^PAGE=P(\d)");
            if (m.Success)
            {
                curPage = "P" + m.Groups[1].Value;
            }
        }

        private void RefreshUi()
        {
            bool online = (sp != null && sp.IsOpen);
            bool fresh = online && lastRx != DateTime.MinValue && (DateTime.Now - lastRx).TotalSeconds < 6;

            if (!online)
            {
                lblTemp.Text = "--.- °C";
                lblHumi.Text = "--.- %RH";
                lblTemp.ForeColor = ColMuted;
                lblHumi.ForeColor = ColMuted;
                lblRun.Text = "0 s";
                lblDht.Text = "DHT11：未连接";
                lblDht.ForeColor = ColMuted;
            }
            else if (!fresh && lastRx == DateTime.MinValue)
            {
                lblTemp.Text = "--.- °C";
                lblHumi.Text = "--.- %RH";
                lblTemp.ForeColor = ColMuted;
                lblHumi.ForeColor = ColMuted;
                lblDht.Text = "DHT11：等待数据";
                lblDht.ForeColor = ColYellow;
            }
            else
            {
                if (!double.IsNaN(tempVal))
                {
                    lblTemp.Text = tempVal.ToString("0.0", System.Globalization.CultureInfo.InvariantCulture) + " °C";
                    lblTemp.ForeColor = (tempVal > tempMax) ? ColRed : ColYellow;
                }
                if (!double.IsNaN(humiVal))
                {
                    lblHumi.Text = humiVal.ToString("0.0", System.Globalization.CultureInfo.InvariantCulture) + " %RH";
                    lblHumi.ForeColor = (humiVal > humiMax) ? ColRed : ColAccent;
                }
                int s = runSeconds;
                lblRun.Text = s.ToString() + " s   (" + (s / 60).ToString("00") + ":" + (s % 60).ToString("00") + ")";
                if (dhtState == "在线")
                {
                    lblDht.Text = "DHT11：在线";
                    lblDht.ForeColor = ColGreen;
                }
                else if (dhtState == "读取错误")
                {
                    lblDht.Text = "DHT11：读取错误";
                    lblDht.ForeColor = ColRed;
                }
                else
                {
                    lblDht.Text = "DHT11：" + dhtState;
                    lblDht.ForeColor = ColYellow;
                }
            }
            lblStateLine.Text = "页面：" + curPage + "     LED：" + curLed + "     蜂鸣器：" + curBeep;
        }

        private void AppendLog(string line)
        {
            if (txtLog == null) return;
            if (txtLog.TextLength > 3500)
                txtLog.Text = txtLog.Text.Substring(txtLog.TextLength - 2000);
            txtLog.AppendText(line + "\n");
            txtLog.SelectionStart = txtLog.TextLength;
            txtLog.ScrollToCaret();
        }

        private void UpdateIdentityLabels()
        {
            lblIdentity.Text = "姓名：" + studentName + "    学号：" + studentId + "    专业：" + studentMajor;
        }

        private void SaveSettingsFromUi()
        {
            studentName = txtName.Text.Trim();
            studentId = txtId.Text.Trim();
            studentMajor = txtMajor.Text.Trim();
            tempMax = (double)numTempMax.Value;
            humiMax = (double)numHumiMax.Value;
            if (studentName.Length == 0) studentName = "未填写";
            if (studentId.Length == 0) studentId = "未填写";
            if (studentMajor.Length == 0) studentMajor = "未填写";
            SaveConfig();
            UpdateIdentityLabels();
            lblSaved.Text = "已保存到 config.ini";
            lblSaved.ForeColor = ColGreen;
        }

        private void LoadConfig()
        {
            try
            {
                if (!File.Exists(ConfigPath)) return;
                string[] lines = File.ReadAllLines(ConfigPath, Encoding.UTF8);
                foreach (string ln in lines)
                {
                    int p = ln.IndexOf('=');
                    if (p <= 0) continue;
                    string k = ln.Substring(0, p).Trim();
                    string v = ln.Substring(p + 1).Trim();
                    if (k == "name") studentName = v;
                    else if (k == "id") studentId = v;
                    else if (k == "major") studentMajor = v;
                    else if (k == "tempMax") double.TryParse(v, System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out tempMax);
                    else if (k == "humiMax") double.TryParse(v, System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out humiMax);
                }
            }
            catch { }
        }

        private void SaveConfig()
        {
            try
            {
                StringBuilder sb = new StringBuilder();
                sb.AppendLine("name=" + studentName);
                sb.AppendLine("id=" + studentId);
                sb.AppendLine("major=" + studentMajor);
                sb.AppendLine("tempMax=" + tempMax.ToString(System.Globalization.CultureInfo.InvariantCulture));
                sb.AppendLine("humiMax=" + humiMax.ToString(System.Globalization.CultureInfo.InvariantCulture));
                File.WriteAllText(ConfigPath, sb.ToString(), new UTF8Encoding(false));
            }
            catch (Exception ex)
            {
                lblSaved.Text = "保存失败：" + ex.Message;
                lblSaved.ForeColor = ColRed;
            }
        }

        [STAThread]
        public static void Main()
        {
            Application.EnableVisualStyles();
            Application.SetCompatibleTextRenderingDefault(false);
            Application.Run(new MainForm());
        }
    }
}