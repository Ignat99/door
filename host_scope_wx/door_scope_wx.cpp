
#include <wx/wx.h>
#include <wx/dcbuffer.h>
#include <wx/filedlg.h>
#include <wx/filename.h>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <errno.h>

#include <vector>
#include <string>
#include <sstream>
#include <fstream>
#include <algorithm>
#include <cstdint>

struct TelemetrySample {
    uint32_t t_ms;
    uint16_t pwm_us;
    uint32_t mag_sum;
    int16_t  gyro_z;
    uint32_t jerk_sum;
    uint16_t shunt_mv;
    uint8_t  state;
};

class ScopeCanvas : public wxPanel {
public:
    ScopeCanvas(wxWindow* parent)
        : wxPanel(parent, wxID_ANY, wxDefaultPosition, wxDefaultSize, wxFULL_REPAINT_ON_RESIZE) {
        SetBackgroundStyle(wxBG_STYLE_PAINT);
        Bind(wxEVT_PAINT, &ScopeCanvas::OnPaint, this);
    }

    void SetData(const std::vector<TelemetrySample>& samples, const wxString& subtitle) {
        m_samples = samples;
        m_subtitle = subtitle;
        Refresh();
    }

    bool SavePng(const wxString& filepath, int width = 1200, int height = 800) {
        wxBitmap bmp(width, height, 24);
        wxMemoryDC memDC(bmp);
        RenderToDC(memDC, width, height);
        memDC.SelectObject(wxNullBitmap);
        return bmp.SaveFile(filepath, wxBITMAP_TYPE_PNG);
    }

private:
    std::vector<TelemetrySample> m_samples;
    wxString m_subtitle = "Ready. Click [Run Full Trace (g)] to capture live telemetry.";

    void OnPaint(wxPaintEvent&) {
        wxAutoBufferedPaintDC dc(this);
        wxSize sz = GetClientSize();
        RenderToDC(dc, sz.GetWidth(), sz.GetHeight());
    }

    template <typename T>
    void DrawChannel(wxDC& dc, const wxRect& box, const wxString& title, const wxString& unit,
                     const wxColour& lineCol, const std::vector<T>& values,
                     bool zeroLine = false) {
        dc.SetPen(wxPen(wxColour(65, 72, 82), 1));
        dc.SetBrush(wxBrush(wxColour(24, 27, 32)));
        dc.DrawRectangle(box);

        if (m_samples.size() < 2 || values.size() < 2) {
            dc.SetTextForeground(wxColour(140, 150, 165));
            dc.DrawText(title + " (no data)", box.GetLeft() + 10, box.GetTop() + 8);
            return;
        }

        uint32_t tMin = m_samples.front().t_ms;
        uint32_t tMax = m_samples.back().t_ms;
        if (tMax <= tMin) tMax = tMin + 1;

        for (size_t i = 0; i + 1 < m_samples.size(); ++i) {
            uint8_t st = m_samples[i].state;
            if (st == 2 || st == 4) {
                int x1 = box.GetLeft() + (int)((double)(m_samples[i].t_ms - tMin) / (tMax - tMin) * box.GetWidth());
                int x2 = box.GetLeft() + (int)((double)(m_samples[i + 1].t_ms - tMin) / (tMax - tMin) * box.GetWidth());
                dc.SetPen(*wxTRANSPARENT_PEN);
                dc.SetBrush(wxBrush(st == 2 ? wxColour(32, 46, 62) : wxColour(70, 32, 36)));
                dc.DrawRectangle(x1, box.GetTop() + 1, std::max(1, x2 - x1), box.GetHeight() - 2);
            }
        }

        double vMin = (double)*std::min_element(values.begin(), values.end());
        double vMax = (double)*std::max_element(values.begin(), values.end());
        if (zeroLine) {
            vMin = std::min(vMin, 0.0);
            vMax = std::max(vMax, 0.0);
        }
        double span = vMax - vMin;
        if (span < 1.0) span = 10.0;
        vMin -= span * 0.10;
        vMax += span * 0.10;

        dc.SetPen(wxPen(wxColour(45, 50, 58), 1, wxPENSTYLE_DOT));
        for (int g = 1; g <= 3; ++g) {
            int gy = box.GetTop() + (box.GetHeight() * g) / 4;
            dc.DrawLine(box.GetLeft() + 1, gy, box.GetRight() - 1, gy);
        }

        if (zeroLine && vMin < 0.0 && vMax > 0.0) {
            int zy = box.GetBottom() - (int)((0.0 - vMin) / (vMax - vMin) * box.GetHeight());
            dc.SetPen(wxPen(wxColour(95, 105, 120), 1, wxPENSTYLE_SHORT_DASH));
            dc.DrawLine(box.GetLeft() + 1, zy, box.GetRight() - 1, zy);
        }

        dc.SetPen(wxPen(lineCol, 2));
        int prevX = 0, prevY = 0;
        for (size_t i = 0; i < m_samples.size(); ++i) {
            double normX = (double)(m_samples[i].t_ms - tMin) / (double)(tMax - tMin);
            double normY = ((double)values[i] - vMin) / (vMax - vMin);
            int px = box.GetLeft() + (int)(normX * (box.GetWidth() - 2)) + 1;
            int py = box.GetBottom() - (int)(normY * (box.GetHeight() - 2)) - 1;
            if (i > 0) {
                dc.DrawLine(prevX, prevY, px, py);
            }
            prevX = px;
            prevY = py;
        }

        wxFont fTitle(9, wxFONTFAMILY_SWISS, wxFONTSTYLE_NORMAL, wxFONTWEIGHT_BOLD);
        dc.SetFont(fTitle);
        dc.SetTextForeground(lineCol);
        dc.DrawText(title, box.GetLeft() + 8, box.GetTop() + 5);

        wxFont fScale(8, wxFONTFAMILY_TELETYPE, wxFONTSTYLE_NORMAL, wxFONTWEIGHT_NORMAL);
        dc.SetFont(fScale);
        dc.SetTextForeground(wxColour(185, 195, 210));
        double rawMax = (double)*std::max_element(values.begin(), values.end());
        double rawMin = (double)*std::min_element(values.begin(), values.end());
        dc.DrawText(wxString::Format("max: %.0f %s", rawMax, unit), box.GetRight() - 115, box.GetTop() + 5);
        dc.DrawText(wxString::Format("min: %.0f %s", rawMin, unit), box.GetRight() - 115, box.GetBottom() - 17);
    }

    void RenderToDC(wxDC& dc, int w, int h) {
        dc.SetBackground(wxBrush(wxColour(16, 18, 22)));
        dc.Clear();

        if (w < 300 || h < 250) return;

        wxFont fHeader(11, wxFONTFAMILY_SWISS, wxFONTSTYLE_NORMAL, wxFONTWEIGHT_BOLD);
        dc.SetFont(fHeader);
        dc.SetTextForeground(wxColour(235, 240, 245));
        dc.DrawText("Olimex Door Drive Test Bench - Model-Based Telemetry (EN 16005 / IEC 61508)", 16, 10);

        wxFont fSub(9, wxFONTFAMILY_SWISS, wxFONTSTYLE_NORMAL, wxFONTWEIGHT_NORMAL);
        dc.SetFont(fSub);
        dc.SetTextForeground(wxColour(160, 175, 190));
        dc.DrawText(m_subtitle, 16, 30);

        int topMargin = 54;
        int bottomMargin = 26;
        int sideMargin = 16;
        int gap = 8;
        int availH = h - topMargin - bottomMargin - gap * 3;
        int chH = availH / 4;
        int chW = w - sideMargin * 2;

        std::vector<uint16_t> vPwm;
        std::vector<uint32_t> vMag;
        std::vector<int16_t>  vGyro;
        std::vector<uint32_t> vJerk;
        vPwm.reserve(m_samples.size());
        vMag.reserve(m_samples.size());
        vGyro.reserve(m_samples.size());
        vJerk.reserve(m_samples.size());

        for (size_t i = 0; i < m_samples.size(); ++i) {
            vPwm.push_back(m_samples[i].pwm_us);
            vMag.push_back(m_samples[i].mag_sum);
            vGyro.push_back(m_samples[i].gyro_z);
            vJerk.push_back(m_samples[i].jerk_sum);
        }

        DrawChannel(dc, wxRect(sideMargin, topMargin + (chH + gap) * 0, chW, chH),
                    "CH1: Actuator Command (Timer1 PWM)", "us", wxColour(86, 182, 245), vPwm, false);

        DrawChannel(dc, wxRect(sideMargin, topMargin + (chH + gap) * 1, chW, chH),
                    "CH2: Left Leaf Position (MAG3110 |M|)", "LSB", wxColour(80, 220, 140), vMag, false);

        DrawChannel(dc, wxRect(sideMargin, topMargin + (chH + gap) * 2, chW, chH),
                    "CH3: Right Leaf Angular Velocity (MPU6050 Gyro Z)", "LSB", wxColour(250, 195, 75), vGyro, true);

        DrawChannel(dc, wxRect(sideMargin, topMargin + (chH + gap) * 3, chW, chH),
                    "CH4: Impact / Jerk Derivative (MPU6050 |dA|)", "LSB", wxColour(245, 95, 110), vJerk, false);

        dc.SetFont(fSub);
        dc.SetTextForeground(wxColour(150, 160, 175));
        if (m_samples.size() >= 2) {
            uint32_t dur = m_samples.back().t_ms - m_samples.front().t_ms;
            dc.DrawText(wxString::Format("Time: 0 ms  --->  %u ms   |   Samples: %u   |   Blue zone = CLOSING, Red zone = ABORTED",
                        dur, (unsigned)m_samples.size()), sideMargin, h - 20);
        }
    }
};

class MainFrame : public wxFrame {
public:
    MainFrame()
        : wxFrame(NULL, wxID_ANY, "Olimex Door Scope (A20-OLinuXino-LIME)",
                  wxDefaultPosition, wxSize(1024, 720)) {
        wxPanel* topPanel = new wxPanel(this);
        wxBoxSizer* mainSizer = new wxBoxSizer(wxVERTICAL);

        wxBoxSizer* barSizer = new wxBoxSizer(wxHORIZONTAL);
        barSizer->Add(new wxStaticText(topPanel, wxID_ANY, "Port:"), 0, wxALIGN_CENTER_VERTICAL | wxRIGHT, 4);

        m_portCtrl = new wxTextCtrl(topPanel, wxID_ANY, "/dev/ttyUSB0", wxDefaultPosition, wxSize(130, -1));
        barSizer->Add(m_portCtrl, 0, wxALIGN_CENTER_VERTICAL | wxRIGHT, 6);

        m_btnConnect = new wxButton(topPanel, wxID_ANY, "Connect");
        barSizer->Add(m_btnConnect, 0, wxALIGN_CENTER_VERTICAL | wxRIGHT, 12);

        m_btnRunFull = new wxButton(topPanel, wxID_ANY, "Run Full Trace (g)");
        m_btnRunCur  = new wxButton(topPanel, wxID_ANY, "Run From Current (G)");
        m_btnOpen    = new wxButton(topPanel, wxID_ANY, "Open (o)");
        m_btnClose   = new wxButton(topPanel, wxID_ANY, "Close (l)");
        m_btnSave    = new wxButton(topPanel, wxID_ANY, "Save PNG + CSV");

        barSizer->Add(m_btnRunFull, 0, wxRIGHT, 4);
        barSizer->Add(m_btnRunCur,  0, wxRIGHT, 8);
        barSizer->Add(m_btnOpen,    0, wxRIGHT, 4);
        barSizer->Add(m_btnClose,   0, wxRIGHT, 8);
        barSizer->Add(m_btnSave,    0, wxRIGHT, 4);

        mainSizer->Add(barSizer, 0, wxALL | wxEXPAND, 8);

        m_canvas = new ScopeCanvas(topPanel);
        mainSizer->Add(m_canvas, 1, wxLEFT | wxRIGHT | wxBOTTOM | wxEXPAND, 8);

        topPanel->SetSizer(mainSizer);
        CreateStatusBar();
        SetStatusText("Disconnected.");

        m_btnConnect->Bind(wxEVT_BUTTON, &MainFrame::OnConnect, this);
        m_btnRunFull->Bind(wxEVT_BUTTON, [this](wxCommandEvent&) { StartCapture('g'); });
        m_btnRunCur->Bind(wxEVT_BUTTON,  [this](wxCommandEvent&) { StartCapture('G'); });
        m_btnOpen->Bind(wxEVT_BUTTON,    [this](wxCommandEvent&) { SendCmd('o'); });
        m_btnClose->Bind(wxEVT_BUTTON,   [this](wxCommandEvent&) { SendCmd('l'); });
        m_btnSave->Bind(wxEVT_BUTTON,    &MainFrame::OnSave, this);

        m_pollTimer.SetOwner(this);
        Bind(wxEVT_TIMER, &MainFrame::OnPollSerial, this);
        Bind(wxEVT_CLOSE_WINDOW, [this](wxCloseEvent& e) {
            ClosePort();
            e.Skip();
        });
    }

private:
    int m_fd = -1;
    bool m_capturing = false;
    bool m_inCsvBlock = false;
    std::string m_rxBuffer;
    std::vector<TelemetrySample> m_samples;

    wxTextCtrl*  m_portCtrl = NULL;
    wxButton*    m_btnConnect = NULL;
    wxButton*    m_btnRunFull = NULL;
    wxButton*    m_btnRunCur  = NULL;
    wxButton*    m_btnOpen    = NULL;
    wxButton*    m_btnClose   = NULL;
    wxButton*    m_btnSave    = NULL;
    ScopeCanvas* m_canvas     = NULL;
    wxTimer      m_pollTimer;

    bool OpenPort(const std::string& dev) {
        ClosePort();
        m_fd = open(dev.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (m_fd < 0) return false;

        struct termios tty;
        memset(&tty, 0, sizeof(tty));
        if (tcgetattr(m_fd, &tty) != 0) {
            ClosePort();
            return false;
        }

        cfsetospeed(&tty, B115200);
        cfsetispeed(&tty, B115200);

        tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
        tty.c_cflag &= ~(PARENB | PARODD | CSTOPB | CRTSCTS);
        tty.c_cflag |= (CLOCAL | CREAD);

        tty.c_iflag &= ~(IXON | IXOFF | IXANY | IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);
        tty.c_lflag &= ~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
        tty.c_oflag &= ~OPOST;

        tty.c_cc[VMIN]  = 0;
        tty.c_cc[VTIME] = 0;

        if (tcsetattr(m_fd, TCSANOW, &tty) != 0) {
            ClosePort();
            return false;
        }
        tcflush(m_fd, TCIOFLUSH);
        return true;
    }

    void ClosePort() {
        m_pollTimer.Stop();
        if (m_fd >= 0) {
            close(m_fd);
            m_fd = -1;
        }
    }

    void OnConnect(wxCommandEvent&) {
        if (m_fd >= 0) {
            ClosePort();
            m_btnConnect->SetLabel("Connect");
            SetStatusText("Disconnected.");
            return;
        }
        std::string dev = m_portCtrl->GetValue().ToStdString();
        if (OpenPort(dev)) {
            m_btnConnect->SetLabel("Disconnect");
            SetStatusText("Connected to " + dev + " @ 115200 8N1");
            m_pollTimer.Start(15);
        } else {
            wxMessageBox("Failed to open " + dev + "\nCheck permissions (dialout group) or USB cable.",
                         "Serial Error", wxOK | wxICON_ERROR);
        }
    }

    void SendCmd(char c) {
        if (m_fd < 0) {
            SetStatusText("Not connected! Click [Connect] first.");
            return;
        }
        ssize_t n = write(m_fd, &c, 1);
        (void)n;
    }

    void StartCapture(char cmd) {
        if (m_fd < 0) {
            SetStatusText("Not connected! Click [Connect] first.");
            return;
        }
        m_samples.clear();
        m_rxBuffer.clear();
        m_capturing = true;
        m_inCsvBlock = false;
        SendCmd(cmd);
        SetStatusText(wxString::Format("Capturing trace (%c)...", cmd));
    }

    void ParseCsvLine(const std::string& line) {
        if (line.find("===CSV_START===") != std::string::npos) {
            m_inCsvBlock = true;
            m_samples.clear();
            return;
        }
        if (line.find("===CSV_END===") != std::string::npos) {
            m_inCsvBlock = false;
            m_capturing = false;
            wxString info = wxString::Format("Captured %u samples (%u ms) | Timestamp: %s",
                                             (unsigned)m_samples.size(),
                                             m_samples.empty() ? 0 : m_samples.back().t_ms,
                                             wxDateTime::Now().Format("%Y-%m-%d %H:%M:%S"));
            m_canvas->SetData(m_samples, info);
            SetStatusText("Trace complete: " + info);
            return;
        }
        if (!m_inCsvBlock || line.empty() || line[0] == 't') return;

        std::stringstream ss(line);
        std::string item;
        std::vector<long> cols;
        while (std::getline(ss, item, ',')) {
            try {
                cols.push_back(std::stol(item));
            } catch (...) {
                return;
            }
        }
        if (cols.size() >= 7) {
            TelemetrySample s;
            s.t_ms     = (uint32_t)cols[0];
            s.pwm_us   = (uint16_t)cols[1];
            s.mag_sum  = (uint32_t)cols[2];
            s.gyro_z   = (int16_t)cols[3];
            s.jerk_sum = (uint32_t)cols[4];
            s.shunt_mv = (uint16_t)cols[5];
            s.state    = (uint8_t)cols[6];
            m_samples.push_back(s);
        }
    }

    void OnPollSerial(wxTimerEvent&) {
        if (m_fd < 0) return;
        char buf[512];
        while (true) {
            ssize_t n = read(m_fd, buf, sizeof(buf));
            if (n > 0) {
                m_rxBuffer.append(buf, (size_t)n);
                size_t pos;
                while ((pos = m_rxBuffer.find('\n')) != std::string::npos) {
                    std::string line = m_rxBuffer.substr(0, pos);
                    if (!line.empty() && line.back() == '\r') line.pop_back();
                    m_rxBuffer.erase(0, pos + 1);
                    ParseCsvLine(line);
                }
            } else {
                break;
            }
        }
    }

    void OnSave(wxCommandEvent&) {
        if (m_samples.empty()) {
            wxMessageBox("No trace captured yet. Run a capture first!", "Empty Trace", wxOK | wxICON_INFORMATION);
            return;
        }
        wxFileDialog dlg(this, "Save Oscillogram PNG (CSV saved alongside)", "", "door_trace_nominal.png",
                         "PNG files (*.png)|*.png", wxFD_SAVE | wxFD_OVERWRITE_PROMPT);
        if (dlg.ShowModal() != wxID_OK) return;

        wxString pngPath = dlg.GetPath();
        wxFileName fn(pngPath);
        fn.SetExt("csv");
        wxString csvPath = fn.GetFullPath();

        bool pngOk = m_canvas->SavePng(pngPath, 1200, 800);

        std::ofstream ofs(csvPath.ToStdString().c_str());
        ofs << "t_ms,pwm_us,mag_sum,gyro_z,jerk_sum,shunt_mv,state\n";
        for (size_t i = 0; i < m_samples.size(); ++i) {
            const TelemetrySample& s = m_samples[i];
            ofs << s.t_ms << "," << s.pwm_us << "," << s.mag_sum << ","
                << s.gyro_z << "," << s.jerk_sum << "," << s.shunt_mv << "," << (int)s.state << "\n";
        }
        ofs.close();

        if (pngOk) {
            SetStatusText("Saved: " + pngPath + " and " + csvPath);
        }
    }
};

class DoorScopeApp : public wxApp {
public:
    virtual bool OnInit() {
        wxInitAllImageHandlers();
        MainFrame* frame = new MainFrame();
        frame->Show(true);
        return true;
    }
};

wxIMPLEMENT_APP(DoorScopeApp);


