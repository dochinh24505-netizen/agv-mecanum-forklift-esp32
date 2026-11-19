package com.example.agvforklift;

import android.annotation.SuppressLint;
import android.content.SharedPreferences;
import android.graphics.Color;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.view.LayoutInflater;
import android.view.MotionEvent;
import android.view.View;
import android.widget.Button;
import android.widget.EditText;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.SeekBar;
import android.widget.TextView;
import android.widget.Toast;

import androidx.appcompat.app.AlertDialog;
import androidx.appcompat.app.AppCompatActivity;
import androidx.core.content.ContextCompat;

import org.json.JSONArray;
import org.json.JSONObject;

import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

public class MainActivity extends AppCompatActivity {

    private static final String PREFS_NAME = "AgvForkliftPrefs";
    private static final String KEY_IP = "esp_ip";
    private static final String KEY_PORT = "esp_port";

    private static final String DEFAULT_IP = "192.168.4.1";
    private static final int DEFAULT_PORT = 80;

    private Esp32Client espClient;
    private SharedPreferences preferences;
    private final Handler telemetryHandler = new Handler(Looper.getMainLooper());
    private boolean isTelemetryRunning = false;

    // UI Top Bar
    private View viewStatusDot;
    private TextView tvIpAddress;
    private TextView tvStatusText;
    private TextView tvRadarDistance;
    private Button btnTabCruise, btnTabLine, btnTabForklift;
    private Button btnEmergencyStop;
    private LinearLayout layoutConnectionStatus;

    // UI Switchable 3 Full-Screen Views
    private LinearLayout layoutCruiseView;
    private LinearLayout layoutLineView;
    private LinearLayout layoutForkliftView;

    // View 1: Cruise View - Mecanum Controls
    private LinearLayout panelMecanum;
    private Button btnForward, btnBackward;
    private Button btnStrafeLeft, btnStrafeRight;
    private Button btnRotateLeft, btnRotateRight;
    private Button btnDiagFL, btnDiagFR, btnDiagBL, btnDiagBR;
    private Button btnStopMove;

    // View 1: Cruise View - Speed, Trim & Quick Open Line Screen
    private Button btnModeManual, btnModeAutoLine, btnOpenLineScreenCard;
    private TextView tvSpeedDisplay;
    private Button btnSpeedSlow, btnSpeedMedium, btnSpeedFast;
    private Button btnSpeedDown, btnSpeedUp;
    private SeekBar sbSpeed;
    private TextView tvTrimStatus;
    private Button btnTrimLessLeft, btnTrimDefault, btnTrimEqual;
    private TextView tvLineMissionStatus;

    // View 1: Cruise View - Sonar HUD & Servo Radar & Terminal
    private TextView tvBigDistance, tvRadarSafetyText;
    private TextView tvRadarLeft, tvRadarRight;
    private Button btnServoLeft, btnServoCenter, btnServoRight, btnServoScan;
    private String lastRadarMsg = "";

    private TextView tvConsoleLog;
    private ScrollView scrollConsole;
    private Button btnClearTerminal;

    // View 2: Dedicated Line Following Screen (Màn hình mới cài đặt & chạy Dò Line)
    private TextView tvLineSelectedDist;
    private EditText etCustomMeters;
    private Button btnApplyCustomMeters;
    private Button btnDist1m, btnDist2m, btnDist3m, btnDist5m, btnDist10m, btnDistInf;

    private TextView tvLineSpeedDisplay;
    private Button btnLineSpdSlow, btnLineSpdStd, btnLineSpdMed, btnLineSpdFast;
    private SeekBar sbLineSpeed;

    private Button btnPolLow, btnPolHigh, btnPolAuto, btnInvertLineSteer;
    private Button btnBackFromLine;

    private TextView tvEyeS1, tvEyeS2, tvEyeS3, tvEyeS4, tvEyeS5;
    private TextView tvLineCenteringStatus;
    private TextView tvLineRadarFront, tvLineRadarLeftRight;
    private TextView tvLineDistanceProgress, tvLineScreenStatus;
    private Button btnLineStart, btnLineStop;

    // View 3: Forklift View - Docking Pad & BTS7960 Master Controls
    private Button btnForkForward, btnForkBackward;
    private Button btnForkStrafeLeft, btnForkStrafeRight;
    private Button btnForkRotateLeft, btnForkRotateRight;
    private Button btnForkDiagFL, btnForkDiagFR, btnForkDiagBL, btnForkDiagBR;
    private Button btnForkStopMove;

    private TextView tvForkStatusMaster;
    private Button btnMasterForkUp, btnMasterForkDown;
    private Button btnReturnCruise;

    // App State
    private int currentSpeed = 70;
    private int currentTrimPercent = 88;
    private float selectedDistanceMeters = 0.0f; // 0 = Vô hạn
    private int selectedLineSpeed = 55;          // 55% chuẩn bám băng dính đen
    private int selectedPolarityMode = 2;        // Mặc định 2: Tự động nhận diện băng dính đen (hoặc 1: Đen=HIGH, 0: Đen=LOW)
    private boolean isSteerInverted = false;

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        setContentView(R.layout.activity_main);

        preferences = getSharedPreferences(PREFS_NAME, MODE_PRIVATE);
        String ip = preferences.getString(KEY_IP, DEFAULT_IP);
        int port = preferences.getInt(KEY_PORT, DEFAULT_PORT);

        initViews();
        setupEspClient(ip, port);
        setupTopBarListeners();
        setupCruiseMecanumControls();
        setupCruiseSpeedControls();
        setupCruiseTrimControls();
        setupCruiseServoControls();
        setupLineScreenControls();
        setupForkliftDockingControls();
        setupForkliftMasterControls();

        switchToCruiseMode();
        startTelemetryPolling();
    }

    private void initViews() {
        // Top Bar
        viewStatusDot = findViewById(R.id.viewStatusDot);
        tvIpAddress = findViewById(R.id.tvIpAddress);
        tvStatusText = findViewById(R.id.tvStatusText);
        tvRadarDistance = findViewById(R.id.tvRadarDistance);
        btnTabCruise = findViewById(R.id.btnTabCruise);
        btnTabLine = findViewById(R.id.btnTabLine);
        btnTabForklift = findViewById(R.id.btnTabForklift);
        btnEmergencyStop = findViewById(R.id.btnEmergencyStop);
        layoutConnectionStatus = findViewById(R.id.layoutConnectionStatus);

        // 3 Main Screens
        layoutCruiseView = findViewById(R.id.layoutCruiseView);
        layoutLineView = findViewById(R.id.layoutLineView);
        layoutForkliftView = findViewById(R.id.layoutForkliftView);

        // Cruise Mecanum Panel
        panelMecanum = findViewById(R.id.panelMecanum);
        btnForward = findViewById(R.id.btnForward);
        btnBackward = findViewById(R.id.btnBackward);
        btnStrafeLeft = findViewById(R.id.btnStrafeLeft);
        btnStrafeRight = findViewById(R.id.btnStrafeRight);
        btnRotateLeft = findViewById(R.id.btnRotateLeft);
        btnRotateRight = findViewById(R.id.btnRotateRight);
        btnDiagFL = findViewById(R.id.btnDiagFL);
        btnDiagFR = findViewById(R.id.btnDiagFR);
        btnDiagBL = findViewById(R.id.btnDiagBL);
        btnDiagBR = findViewById(R.id.btnDiagBR);
        btnStopMove = findViewById(R.id.btnStopMove);

        // Cruise Speed & Trim
        btnModeManual = findViewById(R.id.btnModeManual);
        btnModeAutoLine = findViewById(R.id.btnModeAutoLine);
        btnOpenLineScreenCard = findViewById(R.id.btnOpenLineScreenCard);
        tvSpeedDisplay = findViewById(R.id.tvSpeedDisplay);
        btnSpeedSlow = findViewById(R.id.btnSpeedSlow);
        btnSpeedMedium = findViewById(R.id.btnSpeedMedium);
        btnSpeedFast = findViewById(R.id.btnSpeedFast);
        btnSpeedDown = findViewById(R.id.btnSpeedDown);
        btnSpeedUp = findViewById(R.id.btnSpeedUp);
        sbSpeed = findViewById(R.id.sbSpeed);

        tvTrimStatus = findViewById(R.id.tvTrimStatus);
        btnTrimLessLeft = findViewById(R.id.btnTrimLessLeft);
        btnTrimDefault = findViewById(R.id.btnTrimDefault);
        btnTrimEqual = findViewById(R.id.btnTrimEqual);
        tvLineMissionStatus = findViewById(R.id.tvLineMissionStatus);

        // Cruise Sonar HUD & Servo Radar
        tvBigDistance = findViewById(R.id.tvBigDistance);
        tvRadarSafetyText = findViewById(R.id.tvRadarSafetyText);
        tvRadarLeft = findViewById(R.id.tvRadarLeft);
        tvRadarRight = findViewById(R.id.tvRadarRight);
        btnServoLeft = findViewById(R.id.btnServoLeft);
        btnServoCenter = findViewById(R.id.btnServoCenter);
        btnServoRight = findViewById(R.id.btnServoRight);
        btnServoScan = findViewById(R.id.btnServoScan);

        // Dedicated Line Mode Screen Views
        tvLineSelectedDist = findViewById(R.id.tvLineSelectedDist);
        etCustomMeters = findViewById(R.id.etCustomMeters);
        btnApplyCustomMeters = findViewById(R.id.btnApplyCustomMeters);
        btnDist1m = findViewById(R.id.btnDist1m);
        btnDist2m = findViewById(R.id.btnDist2m);
        btnDist3m = findViewById(R.id.btnDist3m);
        btnDist5m = findViewById(R.id.btnDist5m);
        btnDist10m = findViewById(R.id.btnDist10m);
        btnDistInf = findViewById(R.id.btnDistInf);

        tvLineSpeedDisplay = findViewById(R.id.tvLineSpeedDisplay);
        btnLineSpdSlow = findViewById(R.id.btnLineSpdSlow);
        btnLineSpdStd = findViewById(R.id.btnLineSpdStd);
        btnLineSpdMed = findViewById(R.id.btnLineSpdMed);
        btnLineSpdFast = findViewById(R.id.btnLineSpdFast);
        sbLineSpeed = findViewById(R.id.sbLineSpeed);

        btnPolLow = findViewById(R.id.btnPolLow);
        btnPolHigh = findViewById(R.id.btnPolHigh);
        btnPolAuto = findViewById(R.id.btnPolAuto);
        btnInvertLineSteer = findViewById(R.id.btnInvertLineSteer);
        btnBackFromLine = findViewById(R.id.btnBackFromLine);

        tvEyeS1 = findViewById(R.id.tvEyeS1);
        tvEyeS2 = findViewById(R.id.tvEyeS2);
        tvEyeS3 = findViewById(R.id.tvEyeS3);
        tvEyeS4 = findViewById(R.id.tvEyeS4);
        tvEyeS5 = findViewById(R.id.tvEyeS5);
        tvLineCenteringStatus = findViewById(R.id.tvLineCenteringStatus);
        tvLineRadarFront = findViewById(R.id.tvLineRadarFront);
        tvLineRadarLeftRight = findViewById(R.id.tvLineRadarLeftRight);
        tvLineDistanceProgress = findViewById(R.id.tvLineDistanceProgress);
        tvLineScreenStatus = findViewById(R.id.tvLineScreenStatus);
        btnLineStart = findViewById(R.id.btnLineStart);
        btnLineStop = findViewById(R.id.btnLineStop);

        // Forklift Docking Controls
        btnForkForward = findViewById(R.id.btnForkForward);
        btnForkBackward = findViewById(R.id.btnForkBackward);
        btnForkStrafeLeft = findViewById(R.id.btnForkStrafeLeft);
        btnForkStrafeRight = findViewById(R.id.btnForkStrafeRight);
        btnForkRotateLeft = findViewById(R.id.btnForkRotateLeft);
        btnForkRotateRight = findViewById(R.id.btnForkRotateRight);
        btnForkDiagFL = findViewById(R.id.btnForkDiagFL);
        btnForkDiagFR = findViewById(R.id.btnForkDiagFR);
        btnForkDiagBL = findViewById(R.id.btnForkDiagBL);
        btnForkDiagBR = findViewById(R.id.btnForkDiagBR);
        btnForkStopMove = findViewById(R.id.btnForkStopMove);

        // Forklift Master Controls
        tvForkStatusMaster = findViewById(R.id.tvForkStatusMaster);
        btnMasterForkUp = findViewById(R.id.btnMasterForkUp);
        btnMasterForkDown = findViewById(R.id.btnMasterForkDown);
        btnReturnCruise = findViewById(R.id.btnReturnCruise);

        // Terminal Console
        tvConsoleLog = findViewById(R.id.tvConsoleLog);
        scrollConsole = findViewById(R.id.scrollConsole);
        btnClearTerminal = findViewById(R.id.btnClearTerminal);

        if (btnClearTerminal != null) {
            btnClearTerminal.setOnClickListener(v -> {
                if (tvConsoleLog != null) {
                    String time = new SimpleDateFormat("HH:mm:ss", Locale.getDefault()).format(new Date());
                    tvConsoleLog.setText("[" + time + "] > ĐÃ XÓA NHẬT KÝ.\n");
                }
            });
        }
    }

    private void setupEspClient(String ip, int port) {
        espClient = new Esp32Client(ip, port);
        tvIpAddress.setText(ip);

        espClient.setStatusCallback((isConnected, activeIp) -> runOnUiThread(() -> {
            viewStatusDot.setBackgroundColor(ContextCompat.getColor(this,
                    isConnected ? R.color.status_connected : R.color.status_disconnected));
            tvStatusText.setText(isConnected ? R.string.status_connected : R.string.status_disconnected);
            tvStatusText.setTextColor(ContextCompat.getColor(this,
                    isConnected ? R.color.status_connected : R.color.status_disconnected));
            if (isConnected) {
                logConsole("⚡ WI-FI ONLINE: " + activeIp);
            } else {
                logConsole("⚠️ WI-FI MẤT KẾT NỐI TỚI " + activeIp);
            }
        }));

        espClient.startHeartbeat();
    }

    private void setupTopBarListeners() {
        btnTabCruise.setOnClickListener(v -> switchToCruiseMode());
        if (btnTabLine != null) btnTabLine.setOnClickListener(v -> switchToLineModeScreen());
        btnTabForklift.setOnClickListener(v -> switchToForkliftMode());
        btnReturnCruise.setOnClickListener(v -> switchToCruiseMode());

        layoutConnectionStatus.setOnClickListener(v -> showIpSettingsDialog());
        btnEmergencyStop.setOnClickListener(v -> triggerEmergencyStop());
    }

    // =========================================================================
    // CHUYỂN ĐỔI GIỮA 3 MÀN HÌNH: LÁI TAY (CRUISE) / DÒ LINE MỚI / NÂNG HẠ
    // =========================================================================
    private void switchToCruiseMode() {
        layoutCruiseView.setVisibility(View.VISIBLE);
        layoutLineView.setVisibility(View.GONE);
        layoutForkliftView.setVisibility(View.GONE);

        btnTabCruise.setBackgroundResource(R.drawable.btn_tab_cyber_cruise);
        btnTabCruise.setTextColor(Color.parseColor("#00F0FF"));

        if (btnTabLine != null) {
            btnTabLine.setBackgroundResource(R.drawable.btn_tag_unselected);
            btnTabLine.setTextColor(Color.parseColor("#00FF9D"));
        }

        btnTabForklift.setBackgroundResource(R.drawable.btn_tag_unselected);
        btnTabForklift.setTextColor(Color.parseColor("#94A3B8"));

        sendCommand("MODE_CRUISE", "CHUYỂN: LÁI TAY (ĐẦU = CẢM BIẾN)");
    }

    private void switchToLineModeScreen() {
        layoutCruiseView.setVisibility(View.GONE);
        layoutLineView.setVisibility(View.VISIBLE);
        layoutForkliftView.setVisibility(View.GONE);

        btnTabCruise.setBackgroundResource(R.drawable.btn_tag_unselected);
        btnTabCruise.setTextColor(Color.parseColor("#94A3B8"));

        if (btnTabLine != null) {
            btnTabLine.setBackgroundResource(R.drawable.btn_tab_cyber_cruise);
            btnTabLine.setTextColor(Color.parseColor("#00FF9D"));
        }

        btnTabForklift.setBackgroundResource(R.drawable.btn_tag_unselected);
        btnTabForklift.setTextColor(Color.parseColor("#94A3B8"));

        sendCommand("MODE_LINE", "MỞ MÀN HÌNH CÀI ĐẶT & DÒ LINE 5 MẮT (ĐẦU = CẢM BIẾN)");
        Toast.makeText(this, "⚡ MÀN HÌNH CHẾ ĐỘ DÒ LINE TỰ HÀNH 5 MẮT", Toast.LENGTH_SHORT).show();
    }

    private void switchToForkliftMode() {
        layoutCruiseView.setVisibility(View.GONE);
        layoutLineView.setVisibility(View.GONE);
        layoutForkliftView.setVisibility(View.VISIBLE);

        btnTabCruise.setBackgroundResource(R.drawable.btn_tag_unselected);
        btnTabCruise.setTextColor(Color.parseColor("#94A3B8"));

        if (btnTabLine != null) {
            btnTabLine.setBackgroundResource(R.drawable.btn_tag_unselected);
            btnTabLine.setTextColor(Color.parseColor("#94A3B8"));
        }

        btnTabForklift.setBackgroundResource(R.drawable.btn_tab_cyber_fork);
        btnTabForklift.setTextColor(Color.parseColor("#BD00FF"));

        sendCommand("MODE_FORK", "CHUYỂN: CHẾ ĐỘ NÂNG HẠ (ĐẦU = CỘT FOMEX)");
        Toast.makeText(this, "🏗️ CHẾ ĐỘ NÂNG HẠ FORKLIFT (Đầu: Cột nâng)", Toast.LENGTH_SHORT).show();
    }

    // =========================================================================
    // ĐIỀU KHIỂN CRUISE MODE (LÁI TAY)
    // =========================================================================
    private void setupCruiseMecanumControls() {
        setupTouchButton(btnForward, "F", "S", "TIẾN VỀ CẢM BIẾN");
        setupTouchButton(btnBackward, "B", "S", "LÙI VỀ FOMEX");
        setupTouchButton(btnStrafeLeft, "SL", "S", "TRƯỢT TRÁI");
        setupTouchButton(btnStrafeRight, "SR", "S", "TRƯỢT PHẢI");
        setupTouchButton(btnRotateLeft, "TL", "S", "XOAY TRÁI");
        setupTouchButton(btnRotateRight, "TR", "S", "XOAY PHẢI");

        setupTouchButton(btnDiagFL, "FL", "S", "TIẾN-TRÁI");
        setupTouchButton(btnDiagFR, "FR", "S", "TIẾN-PHẢI");
        setupTouchButton(btnDiagBL, "BL", "S", "LÙI-TRÁI");
        setupTouchButton(btnDiagBR, "BR", "S", "LÙI-PHẢI");

        btnStopMove.setOnClickListener(v -> sendCommand("S", "DỪNG BÁNH XE"));
    }

    private void setupCruiseSpeedControls() {
        updateSpeedDisplay(currentSpeed);
        updateSpeedButtonsStyle(currentSpeed);

        if (btnSpeedDown != null) btnSpeedDown.setOnClickListener(v -> setSpeed(currentSpeed - 10));
        if (btnSpeedUp != null)   btnSpeedUp.setOnClickListener(v -> setSpeed(currentSpeed + 10));
        if (btnSpeedSlow != null) btnSpeedSlow.setOnClickListener(v -> setSpeed(40));
        if (btnSpeedMedium != null) btnSpeedMedium.setOnClickListener(v -> setSpeed(70));
        if (btnSpeedFast != null) btnSpeedFast.setOnClickListener(v -> setSpeed(100));

        if (sbSpeed != null) {
            sbSpeed.setOnSeekBarChangeListener(new SeekBar.OnSeekBarChangeListener() {
                @Override
                public void onProgressChanged(SeekBar seekBar, int progress, boolean fromUser) {
                    currentSpeed = Math.max(20, progress);
                    updateSpeedDisplay(currentSpeed);
                    updateSpeedButtonsStyle(currentSpeed);
                }
                @Override public void onStartTrackingTouch(SeekBar seekBar) {}
                @Override public void onStopTrackingTouch(SeekBar seekBar) {
                    sendCommand("SPEED:" + currentSpeed, "TỐC ĐỘ: " + currentSpeed + "%");
                }
            });
        }

        btnModeManual.setOnClickListener(v -> switchToCruiseMode());
        // Khi bấm vào nút ⚡ DÒ LINE -> Mở ngay màn hình mới chuyên biệt cho Dò Line
        btnModeAutoLine.setOnClickListener(v -> switchToLineModeScreen());
        if (btnOpenLineScreenCard != null) {
            btnOpenLineScreenCard.setOnClickListener(v -> switchToLineModeScreen());
        }
    }

    private void setSpeed(int speed) {
        currentSpeed = Math.max(20, Math.min(100, speed));
        if (sbSpeed != null) sbSpeed.setProgress(currentSpeed);
        updateSpeedDisplay(currentSpeed);
        updateSpeedButtonsStyle(currentSpeed);
        sendCommand("SPEED:" + currentSpeed, "ĐỔI TỐC ĐỘ: " + currentSpeed + "%");
    }

    private void updateSpeedDisplay(int speed) {
        if (speed <= 40) {
            tvSpeedDisplay.setText(String.format(Locale.getDefault(), "TỐC ĐỘ: %d%% (PWM 135 - 🐢 BÒ CHẬM ÊM)", speed));
        } else if (speed <= 70) {
            tvSpeedDisplay.setText(String.format(Locale.getDefault(), "TỐC ĐỘ: %d%% (PWM 185 - 🚗 VỪA TIÊU CHUẨN)", speed));
        } else {
            tvSpeedDisplay.setText(String.format(Locale.getDefault(), "TỐC ĐỘ: %d%% (PWM 245 - 🚀 NHANH TỐI ĐA)", speed));
        }
    }

    private void updateSpeedButtonsStyle(int speed) {
        if (btnSpeedSlow == null || btnSpeedMedium == null || btnSpeedFast == null) return;
        btnSpeedSlow.setBackgroundResource(speed == 40 ? R.drawable.btn_tag_selected : R.drawable.btn_tag_unselected);
        btnSpeedMedium.setBackgroundResource(speed == 70 ? R.drawable.btn_tag_selected : R.drawable.btn_tag_unselected);
        btnSpeedFast.setBackgroundResource(speed == 100 ? R.drawable.btn_tag_selected : R.drawable.btn_tag_unselected);
    }

    private void setupCruiseTrimControls() {
        updateTrimUI();
        if (btnTrimLessLeft != null) btnTrimLessLeft.setOnClickListener(v -> setTrim(82));
        if (btnTrimDefault != null)  btnTrimDefault.setOnClickListener(v -> setTrim(88));
        if (btnTrimEqual != null)    btnTrimEqual.setOnClickListener(v -> setTrim(100));
    }

    private void setTrim(int percent) {
        currentTrimPercent = percent;
        updateTrimUI();
        sendCommand("TRIM:" + percent, "CÂN BẰNG BÁNH TRÁI: " + percent + "%");
        Toast.makeText(this, "Đã chỉnh cân bằng bánh Trái: " + percent + "%", Toast.LENGTH_SHORT).show();
    }

    private void updateTrimUI() {
        if (tvTrimStatus != null) {
            tvTrimStatus.setText(String.format(Locale.getDefault(), "⚖️ CÂN BẰNG LÁI: BÁNH TRÁI %d%% | PHẢI 100%%", currentTrimPercent));
        }
        if (btnTrimLessLeft != null) btnTrimLessLeft.setBackgroundResource(currentTrimPercent == 82 ? R.drawable.btn_tag_selected : R.drawable.btn_tag_unselected);
        if (btnTrimDefault != null)  btnTrimDefault.setBackgroundResource(currentTrimPercent == 88 ? R.drawable.btn_tag_selected : R.drawable.btn_tag_unselected);
        if (btnTrimEqual != null)    btnTrimEqual.setBackgroundResource(currentTrimPercent == 100 ? R.drawable.btn_tag_selected : R.drawable.btn_tag_unselected);
    }

    private void setupCruiseServoControls() {
        if (btnServoLeft != null) {
            btnServoLeft.setOnClickListener(v -> {
                updateServoButtons(135);
                sendCommand("SERVO:135", "SERVO LIẾC TRÁI (135°)");
            });
        }
        if (btnServoCenter != null) {
            btnServoCenter.setOnClickListener(v -> {
                updateServoButtons(90);
                sendCommand("SERVO:90", "SERVO NHÌN THẲNG (90°)");
            });
        }
        if (btnServoRight != null) {
            btnServoRight.setOnClickListener(v -> {
                updateServoButtons(45);
                sendCommand("SERVO:45", "SERVO LIẾC PHẢI (45°)");
            });
        }
        if (btnServoScan != null) {
            btnServoScan.setOnClickListener(v -> {
                sendCommand("SERVO_SCAN", "QUÉT RADAR 3 HƯỚNG");
                logConsole("🔍 [RADAR] ĐANG QUÉT 3 HƯỚNG (TRÁI - THẲNG - PHẢI)...");
            });
        }
    }

    private void updateServoButtons(int angle) {
        if (btnServoLeft != null) btnServoLeft.setBackgroundResource(angle == 135 ? R.drawable.btn_tag_selected : R.drawable.btn_tag_unselected);
        if (btnServoCenter != null) btnServoCenter.setBackgroundResource(angle == 90 ? R.drawable.btn_tag_selected : R.drawable.btn_tag_unselected);
        if (btnServoRight != null) btnServoRight.setBackgroundResource(angle == 45 ? R.drawable.btn_tag_selected : R.drawable.btn_tag_unselected);
    }

    // =========================================================================
    // MÀN HÌNH MỚI: CÀI ĐẶT CHƯƠNG TRÌNH & CHẠY DÒ LINE 5 MẮT + NÉ VẬT CẢN
    // =========================================================================
    private void setupLineScreenControls() {
        // 1. Chọn nhanh số mét (1M, 2M, 3M, 5M, 10M, VÔ HẠN)
        View.OnClickListener distPresetClick = v -> {
            int id = v.getId();
            if (id == R.id.btnDist1m) selectedDistanceMeters = 1.0f;
            else if (id == R.id.btnDist2m) selectedDistanceMeters = 2.0f;
            else if (id == R.id.btnDist3m) selectedDistanceMeters = 3.0f;
            else if (id == R.id.btnDist5m) selectedDistanceMeters = 5.0f;
            else if (id == R.id.btnDist10m) selectedDistanceMeters = 10.0f;
            else selectedDistanceMeters = 0.0f; // Vô hạn

            if (etCustomMeters != null) {
                if (selectedDistanceMeters > 0) {
                    etCustomMeters.setText(String.format(Locale.US, "%.1f", selectedDistanceMeters).replace(".0", ""));
                } else {
                    etCustomMeters.setText("");
                }
            }
            updateLineDistanceSelectionUI();
        };

        if (btnDist1m != null) btnDist1m.setOnClickListener(distPresetClick);
        if (btnDist2m != null) btnDist2m.setOnClickListener(distPresetClick);
        if (btnDist3m != null) btnDist3m.setOnClickListener(distPresetClick);
        if (btnDist5m != null) btnDist5m.setOnClickListener(distPresetClick);
        if (btnDist10m != null) btnDist10m.setOnClickListener(distPresetClick);
        if (btnDistInf != null) btnDistInf.setOnClickListener(distPresetClick);

        // Nút áp dụng số mét tùy chọn từ ô nhập
        if (btnApplyCustomMeters != null) {
            btnApplyCustomMeters.setOnClickListener(v -> {
                applyTypedMeters();
                Toast.makeText(this, "Đã đặt hành trình: " +
                        (selectedDistanceMeters > 0 ? selectedDistanceMeters + " mét" : "∞ Vô hạn"), Toast.LENGTH_SHORT).show();
            });
        }

        // 2. Cài đặt tốc độ xe khi dò line
        if (btnLineSpdSlow != null) btnLineSpdSlow.setOnClickListener(v -> setLineSpeed(40));
        if (btnLineSpdStd != null)  btnLineSpdStd.setOnClickListener(v -> setLineSpeed(55));
        if (btnLineSpdMed != null)  btnLineSpdMed.setOnClickListener(v -> setLineSpeed(70));
        if (btnLineSpdFast != null) btnLineSpdFast.setOnClickListener(v -> setLineSpeed(85));

        if (sbLineSpeed != null) {
            sbLineSpeed.setOnSeekBarChangeListener(new SeekBar.OnSeekBarChangeListener() {
                @Override
                public void onProgressChanged(SeekBar seekBar, int progress, boolean fromUser) {
                    selectedLineSpeed = Math.max(30, progress);
                    updateLineSpeedUI();
                }
                @Override public void onStartTrackingTouch(SeekBar seekBar) {}
                @Override public void onStopTrackingTouch(SeekBar seekBar) {
                    sendCommand("SPEED:" + selectedLineSpeed, "TỐC ĐỘ DÒ LINE: " + selectedLineSpeed + "%");
                }
            });
        }

        // 3. Cấu hình cực tính cảm biến Đen/Trắng & Đảo chiều sửa lái
        if (btnPolLow != null) {
            btnPolLow.setOnClickListener(v -> {
                selectedPolarityMode = 0;
                updatePolarityUI();
                sendCommand("LINE_POL_LOW", "CẢM BIẾN LINE: ĐEN = LOW (0)");
            });
        }
        if (btnPolHigh != null) {
            btnPolHigh.setOnClickListener(v -> {
                selectedPolarityMode = 1;
                updatePolarityUI();
                sendCommand("LINE_POL_HIGH", "CẢM BIẾN LINE: ĐEN = HIGH (1)");
            });
        }
        if (btnPolAuto != null) {
            btnPolAuto.setOnClickListener(v -> {
                selectedPolarityMode = 2;
                updatePolarityUI();
                sendCommand("LINE_POL_AUTO", "CẢM BIẾN LINE: TỰ ĐỘNG NHẬN DIỆN");
            });
        }
        if (btnInvertLineSteer != null) {
            btnInvertLineSteer.setOnClickListener(v -> {
                isSteerInverted = !isSteerInverted;
                btnInvertLineSteer.setBackgroundResource(isSteerInverted ? R.drawable.btn_tag_selected : R.drawable.btn_tag_unselected);
                sendCommand("LINE_STEER_INV", "ĐẢO HƯỚNG SỬA LÁI TRÁI/PHẢI");
                Toast.makeText(this, isSteerInverted ? "Đã bật đảo chiều sửa lái Trái/Phải" : "Chiều sửa lái Mặc định", Toast.LENGTH_SHORT).show();
            });
        }

        // 4. Nút BẮT ĐẦU CHẠY DÒ LINE & DỪNG DÒ LINE
        if (btnLineStart != null) {
            btnLineStart.setOnClickListener(v -> {
                // Nếu người dùng vừa gõ số mét vào ô EditText mà chưa bấm nút Đặt số mét thì tự lấy luôn
                if (etCustomMeters != null && etCustomMeters.getText() != null) {
                    String typed = etCustomMeters.getText().toString().trim().replace(',', '.');
                    if (!typed.isEmpty()) {
                        try {
                            float val = Float.parseFloat(typed);
                            if (val >= 0.5f) selectedDistanceMeters = val;
                        } catch (Exception ignored) {}
                    }
                }
                updateLineDistanceSelectionUI();

                String distArg = String.format(Locale.US, "%.1f", selectedDistanceMeters);
                String cmd = "LINE_START:" + distArg + ":" + selectedLineSpeed + ":" + selectedPolarityMode + ":1";
                String distLabel = (selectedDistanceMeters > 0) ? (distArg + " Mét") : "∞ Vô hạn";

                sendCommand(cmd, "BẮT ĐẦU DÒ LINE (" + distLabel + " | Tốc độ " + selectedLineSpeed + "%)");
                if (tvLineScreenStatus != null) {
                    tvLineScreenStatus.setText("🚀 ĐANG CHẠY DÒ LINE: " + distLabel + " | Tốc độ " + selectedLineSpeed + "% | Tự né vật cản <=25cm");
                    tvLineScreenStatus.setTextColor(Color.parseColor("#00FF9D"));
                }
                Toast.makeText(this, "🚀 BẮT ĐẦU CHẠY DÒ LINE (" + distLabel + ")!", Toast.LENGTH_SHORT).show();
            });
        }

        if (btnLineStop != null) {
            btnLineStop.setOnClickListener(v -> {
                sendCommand("LINE_STOP", "DỪNG DÒ LINE");
                if (tvLineScreenStatus != null) {
                    tvLineScreenStatus.setText("⏹ ĐÃ DỪNG DÒ LINE (Sẵn sàng cài đặt chương trình mới)");
                    tvLineScreenStatus.setTextColor(Color.parseColor("#FFE600"));
                }
                Toast.makeText(this, "⏹ Đã dừng xe dò line!", Toast.LENGTH_SHORT).show();
            });
        }

        if (btnBackFromLine != null) {
            btnBackFromLine.setOnClickListener(v -> {
                sendCommand("LINE_STOP", "THOÁT CHẾ ĐỘ DÒ LINE VỀ LÁI TAY");
                switchToCruiseMode();
            });
        }

        updateLineDistanceSelectionUI();
        updateLineSpeedUI();
        updatePolarityUI();
    }

    private void applyTypedMeters() {
        if (etCustomMeters == null || etCustomMeters.getText() == null) return;
        String raw = etCustomMeters.getText().toString().trim().replace(',', '.');
        if (raw.isEmpty()) {
            selectedDistanceMeters = 0.0f;
        } else {
            try {
                float val = Float.parseFloat(raw);
                if (val <= 0.0f) {
                    selectedDistanceMeters = 0.0f;
                } else {
                    selectedDistanceMeters = Math.max(1.0f, Math.min(999.0f, val));
                }
            } catch (Exception e) {
                selectedDistanceMeters = 0.0f;
            }
        }
        updateLineDistanceSelectionUI();
    }

    private void updateLineDistanceSelectionUI() {
        if (btnDist1m != null) btnDist1m.setBackgroundResource(Math.abs(selectedDistanceMeters - 1.0f) < 0.05f ? R.drawable.btn_tag_selected : R.drawable.btn_tag_unselected);
        if (btnDist2m != null) btnDist2m.setBackgroundResource(Math.abs(selectedDistanceMeters - 2.0f) < 0.05f ? R.drawable.btn_tag_selected : R.drawable.btn_tag_unselected);
        if (btnDist3m != null) btnDist3m.setBackgroundResource(Math.abs(selectedDistanceMeters - 3.0f) < 0.05f ? R.drawable.btn_tag_selected : R.drawable.btn_tag_unselected);
        if (btnDist5m != null) btnDist5m.setBackgroundResource(Math.abs(selectedDistanceMeters - 5.0f) < 0.05f ? R.drawable.btn_tag_selected : R.drawable.btn_tag_unselected);
        if (btnDist10m != null) btnDist10m.setBackgroundResource(Math.abs(selectedDistanceMeters - 10.0f) < 0.05f ? R.drawable.btn_tag_selected : R.drawable.btn_tag_unselected);
        if (btnDistInf != null) btnDistInf.setBackgroundResource(selectedDistanceMeters <= 0.0f ? R.drawable.btn_tag_selected : R.drawable.btn_tag_unselected);

        if (tvLineSelectedDist != null) {
            if (selectedDistanceMeters <= 0.0f) {
                tvLineSelectedDist.setText("📏 KHOẢNG CÁCH HÀNH TRÌNH: ∞ VÔ HẠN (CHẠY LIÊN TỤC)");
            } else {
                tvLineSelectedDist.setText(String.format(Locale.US, "📏 KHOẢNG CÁCH HÀNH TRÌNH: %.1f MÉT (ĐỦ CỰ LY TỰ DỪNG)", selectedDistanceMeters));
            }
        }
    }

    private void setLineSpeed(int spd) {
        selectedLineSpeed = Math.max(30, Math.min(100, spd));
        if (sbLineSpeed != null) sbLineSpeed.setProgress(selectedLineSpeed);
        updateLineSpeedUI();
        sendCommand("SPEED:" + selectedLineSpeed, "ĐẶT TỐC ĐỘ DÒ LINE: " + selectedLineSpeed + "%");
    }

    private void updateLineSpeedUI() {
        if (tvLineSpeedDisplay != null) {
            String desc;
            if (selectedLineSpeed <= 45) desc = "🐢 CHẬM - BÁM CUA GẮT RẤT CHẮC";
            else if (selectedLineSpeed <= 60) desc = "🎯 CHUẨN - ÊM & BÁM LINE TỐT NHẤT";
            else if (selectedLineSpeed <= 75) desc = "🚗 VỪA - TỐC ĐỘ HÀNH TRÌNH";
            else desc = "🚀 NHANH - ĐƯỜNG THẲNG DÀI";
            tvLineSpeedDisplay.setText(String.format(Locale.getDefault(), "🚀 TỐC ĐỘ XE DÒ LINE: %d%% (%s)", selectedLineSpeed, desc));
        }
        if (btnLineSpdSlow != null) btnLineSpdSlow.setBackgroundResource(selectedLineSpeed == 40 ? R.drawable.btn_tag_selected : R.drawable.btn_tag_unselected);
        if (btnLineSpdStd != null)  btnLineSpdStd.setBackgroundResource(selectedLineSpeed == 55 ? R.drawable.btn_tag_selected : R.drawable.btn_tag_unselected);
        if (btnLineSpdMed != null)  btnLineSpdMed.setBackgroundResource(selectedLineSpeed == 70 ? R.drawable.btn_tag_selected : R.drawable.btn_tag_unselected);
        if (btnLineSpdFast != null) btnLineSpdFast.setBackgroundResource(selectedLineSpeed == 85 ? R.drawable.btn_tag_selected : R.drawable.btn_tag_unselected);
    }

    private void updatePolarityUI() {
        if (btnPolLow != null)  btnPolLow.setBackgroundResource(selectedPolarityMode == 0 ? R.drawable.btn_tag_selected : R.drawable.btn_tag_unselected);
        if (btnPolHigh != null) btnPolHigh.setBackgroundResource(selectedPolarityMode == 1 ? R.drawable.btn_tag_selected : R.drawable.btn_tag_unselected);
        if (btnPolAuto != null) btnPolAuto.setBackgroundResource(selectedPolarityMode == 2 ? R.drawable.btn_tag_selected : R.drawable.btn_tag_unselected);
    }

    // =========================================================================
    // ĐIỀU KHIỂN FORKLIFT MODE (ĐẦU LÀ CỘT NÂNG FOMEX)
    // =========================================================================
    private void setupForkliftDockingControls() {
        setupTouchButton(btnForkForward, "F", "S", "TIẾN XỎ CÀNG VÀO PALLET");
        setupTouchButton(btnForkBackward, "B", "S", "LÙI RÚT CÀNG KHỎI PALLET");
        setupTouchButton(btnForkStrafeLeft, "SL", "S", "RÊ TRÁI CĂN TIM PALLET");
        setupTouchButton(btnForkStrafeRight, "SR", "S", "RÊ PHẢI CĂN TIM PALLET");
        setupTouchButton(btnForkRotateLeft, "TL", "S", "XOAY CĂN TRÁI");
        setupTouchButton(btnForkRotateRight, "TR", "S", "XOAY CĂN PHẢI");

        setupTouchButton(btnForkDiagFL, "FL", "S", "XỎ LỆCH TRÁI");
        setupTouchButton(btnForkDiagFR, "FR", "S", "XỎ LỆCH PHẢI");
        setupTouchButton(btnForkDiagBL, "BL", "S", "RÚT LỆCH TRÁI");
        setupTouchButton(btnForkDiagBR, "BR", "S", "RÚT LỆCH PHẢI");

        btnForkStopMove.setOnClickListener(v -> sendCommand("S", "DỪNG BÁNH XE"));
    }

    private void setupForkliftMasterControls() {
        setupForkMasterButton(btnMasterForkUp, "U", "SU", "NÂNG CÀNG", "ĐANG NÂNG CÀNG (RPWM D18)...");
        setupForkMasterButton(btnMasterForkDown, "D", "SU", "HẠ CÀNG", "ĐANG HẠ CÀNG (LPWM D19)...");
    }

    @SuppressLint("ClickableViewAccessibility")
    private void setupForkMasterButton(Button button, final String pressCmd, final String releaseCmd,
                                       final String desc, final String activeText) {
        button.setOnTouchListener((v, event) -> {
            int action = event.getAction();
            if (action == MotionEvent.ACTION_DOWN) {
                tvForkStatusMaster.setText(activeText);
                tvForkStatusMaster.setTextColor(Color.parseColor("#FFE600"));
                sendCommand(pressCmd, desc);
                return true;
            } else if (action == MotionEvent.ACTION_UP || action == MotionEvent.ACTION_CANCEL) {
                tvForkStatusMaster.setText("TRẠNG THÁI: SẴN SÀNG (ĐỘNG CƠ ĐANG DỪNG)");
                tvForkStatusMaster.setTextColor(Color.parseColor("#00FF9D"));
                sendCommand(releaseCmd, "DỪNG NÂNG HẠ");
                return true;
            }
            return false;
        });
    }

    private void triggerEmergencyStop() {
        sendCommand("ESTOP", "!!! DỪNG KHẨN CẤP TOÀN BỘ !!!");
        Toast.makeText(this, "🚨 ĐÃ KÍCH HOẠT DỪNG KHẨN CẤP!", Toast.LENGTH_LONG).show();
    }

    @SuppressLint("ClickableViewAccessibility")
    private void setupTouchButton(Button button, final String pressCmd, final String releaseCmd, final String desc) {
        button.setOnTouchListener((v, event) -> {
            int action = event.getAction();
            if (action == MotionEvent.ACTION_DOWN) {
                sendCommand(pressCmd, desc);
                return true;
            } else if (action == MotionEvent.ACTION_UP || action == MotionEvent.ACTION_CANCEL) {
                sendCommand(releaseCmd, "DỪNG");
                return true;
            }
            return false;
        });
    }

    private void logConsole(String message) {
        if (tvConsoleLog == null) return;
        String time = new SimpleDateFormat("HH:mm:ss", Locale.getDefault()).format(new Date());
        runOnUiThread(() -> {
            CharSequence current = tvConsoleLog.getText();
            if (current != null && current.length() > 5500) {
                String trimmed = current.subSequence(current.length() - 3500, current.length()).toString();
                int firstNewline = trimmed.indexOf('\n');
                if (firstNewline != -1) {
                    trimmed = trimmed.substring(firstNewline + 1);
                }
                tvConsoleLog.setText(trimmed);
            }
            tvConsoleLog.append("[" + time + "] " + message + "\n");
            if (scrollConsole != null) {
                scrollConsole.post(() -> scrollConsole.fullScroll(View.FOCUS_DOWN));
            }
        });
    }

    private void sendCommand(final String cmd, final String description) {
        if (description != null && !description.isEmpty()) {
            logConsole("LỆNH: " + description + " [" + cmd + "]");
        }
        if (espClient != null) {
            espClient.sendCommand(cmd, null);
        }
    }

    // =========================================================================
    // ĐỌC TRẠNG THÁI ESP32 THỜI GIAN THỰC (5 MẮT LINE, SIÊU ÂM, SERVO, HÀNH TRÌNH)
    // =========================================================================
    private void startTelemetryPolling() {
        if (isTelemetryRunning) return;
        isTelemetryRunning = true;

        Runnable pollRunnable = new Runnable() {
            @Override
            public void run() {
                if (!isTelemetryRunning) return;
                if (espClient != null) {
                    espClient.sendCommand("STATUS", new Esp32Client.CommandCallback() {
                        @Override
                        public void onSuccess(String command, String response) {
                            parseStatusJson(response);
                        }

                        @Override
                        public void onError(String command, String errorMessage) {}
                    });
                }
                telemetryHandler.postDelayed(this, 500);
            }
        };
        telemetryHandler.postDelayed(pollRunnable, 500);
    }

    private void updateEyeBox(TextView tv, String label, int isBlack, boolean isCenter) {
        if (tv == null) return;
        if (isBlack == 1) {
            tv.setBackgroundResource(R.drawable.btn_tag_selected);
            tv.setTextColor(Color.parseColor("#00FF9D"));
            tv.setText(label + "\n● ĐEN");
        } else {
            tv.setBackgroundResource(R.drawable.btn_tag_unselected);
            tv.setTextColor(Color.parseColor(isCenter ? "#38BDF8" : "#94A3B8"));
            tv.setText(label + "\n○ TRẮNG");
        }
    }

    private void parseStatusJson(String jsonStr) {
        try {
            if (jsonStr == null || !jsonStr.startsWith("{")) return;
            JSONObject json = new JSONObject(jsonStr);

            int dist = json.optInt("dist", 999);
            int servoAngle = json.optInt("servo", 90);
            boolean obstacle = json.optBoolean("obstacle", false);

            if (dist > 0 && dist < 300) {
                String distText = dist + " CM";
                tvBigDistance.setText(distText);
                tvRadarDistance.setText("📡 RADAR: " + distText + " (" + servoAngle + "°)");

                if (tvLineRadarFront != null) {
                    tvLineRadarFront.setText("📡 VẬT CẢN TRƯỚC: " + distText + " (Servo " + servoAngle + "°)");
                    tvLineRadarFront.setTextColor(Color.parseColor(dist <= 25 ? "#FF0055" : "#00FF9D"));
                }

                if (dist <= 25 || obstacle) {
                    tvRadarDistance.setTextColor(Color.parseColor("#FF0055"));
                    tvBigDistance.setTextColor(Color.parseColor("#FF0055"));
                    tvRadarSafetyText.setText("🚨 CẢNH BÁO: VẬT CẢN <=25CM! (Góc " + servoAngle + "°)");
                    tvRadarSafetyText.setTextColor(Color.parseColor("#FF0055"));
                } else {
                    tvRadarDistance.setTextColor(Color.parseColor("#00FF9D"));
                    tvBigDistance.setTextColor(Color.parseColor("#00FF9D"));
                    tvRadarSafetyText.setText("✅ ĐƯỜNG THOÁNG: " + distText + " | SERVO: " + servoAngle + "°");
                    tvRadarSafetyText.setTextColor(Color.parseColor("#00FF9D"));
                }
            } else if (dist == 300) {
                tvBigDistance.setText(">300 CM");
                tvBigDistance.setTextColor(Color.parseColor("#00FF9D"));
                tvRadarDistance.setText("📡 RADAR: >300 CM (" + servoAngle + "°)");
                tvRadarDistance.setTextColor(Color.parseColor("#00FF9D"));
                tvRadarSafetyText.setText("✅ ĐƯỜNG THOÁNG (>3 Mét)");
                tvRadarSafetyText.setTextColor(Color.parseColor("#00FF9D"));
                if (tvLineRadarFront != null) {
                    tvLineRadarFront.setText("📡 VẬT CẢN TRƯỚC: >300 CM (Đường trống)");
                    tvLineRadarFront.setTextColor(Color.parseColor("#00FF9D"));
                }
            } else {
                tvBigDistance.setText("CHƯA CẮM");
                tvBigDistance.setTextColor(Color.parseColor("#94A3B8"));
                tvRadarDistance.setText("📡 RADAR: CHƯA CÓ XUNG (D5/D17)");
                tvRadarDistance.setTextColor(Color.parseColor("#94A3B8"));
                tvRadarSafetyText.setText("⚪ Cảm biến HC-SR04 chưa nhận phản hồi");
                tvRadarSafetyText.setTextColor(Color.parseColor("#94A3B8"));
                if (tvLineRadarFront != null) {
                    tvLineRadarFront.setText("📡 VẬT CẢN TRƯỚC: CHƯA NHẬN XUNG ECHO");
                    tvLineRadarFront.setTextColor(Color.parseColor("#94A3B8"));
                }
            }

            // Cập nhật khoảng cách 2 bên do Servo quét
            int distL = json.optInt("distL", 999);
            int distR = json.optInt("distR", 999);
            String strL = (distL > 0 && distL < 999) ? (distL + "cm") : "--";
            String strR = (distR > 0 && distR < 999) ? (distR + "cm") : "--";

            if (tvRadarLeft != null) {
                tvRadarLeft.setText("⬅️ T: " + strL);
                tvRadarLeft.setTextColor((distL > 0 && distL <= 25) ? Color.parseColor("#FF0055") : Color.parseColor("#00F0FF"));
            }
            if (tvRadarRight != null) {
                tvRadarRight.setText("➡️ P: " + strR);
                tvRadarRight.setTextColor((distR > 0 && distR <= 25) ? Color.parseColor("#FF0055") : Color.parseColor("#00F0FF"));
            }
            if (tvLineRadarLeftRight != null) {
                tvLineRadarLeftRight.setText("⬅ Trái: " + strL + " | Phải: " + strR + " ➡");
            }

            // Cập nhật tiến độ quãng đường và trạng thái dò line
            double lineDist = json.optDouble("lineDist", 0.0);
            double lineTarget = json.optDouble("lineTarget", 0.0);
            String lineStateStr = json.optString("lineState", "");
            boolean lineRun = json.optBoolean("lineRun", false);

            if (tvLineDistanceProgress != null) {
                String targetTxt = (lineTarget > 0.05)
                        ? String.format(Locale.US, "%.1f MÉT", lineTarget)
                        : "∞ VÔ HẠN";
                tvLineDistanceProgress.setText(String.format(Locale.US,
                        "📏 HÀNH TRÌNH ĐÃ ĐI: %.2f MÉT / MỤC TIÊU: %s", lineDist, targetTxt));
            }
            if (tvLineScreenStatus != null && !lineStateStr.isEmpty()) {
                tvLineScreenStatus.setText(lineStateStr);
                tvLineScreenStatus.setTextColor(Color.parseColor(lineRun ? "#00FF9D" : "#38BDF8"));
            }

            // Tự động in kết quả quét ra Terminal nếu có thông điệp radar mới
            String radarMsg = json.optString("radarMsg", "");
            if (!radarMsg.isEmpty() && !radarMsg.equals(lastRadarMsg)) {
                lastRadarMsg = radarMsg;
                logConsole(radarMsg);
            }

            // Cập nhật 5 mắt cảm biến Dò line thời gian thực (S1=D34, S2=D35, S3=D21, S4=D22, S5=D23)
            if (json.has("s")) {
                JSONArray sArr = json.getJSONArray("s");
                if (sArr.length() == 5) {
                    int s1 = sArr.getInt(0);
                    int s2 = sArr.getInt(1);
                    int s3 = sArr.getInt(2);
                    int s4 = sArr.getInt(3);
                    int s5 = sArr.getInt(4);

                    updateEyeBox(tvEyeS1, "S1 (D34)\nTRÁI NGOÀI", s1, false);
                    updateEyeBox(tvEyeS2, "S2 (D35)\nTRÁI GIỮA",  s2, false);
                    updateEyeBox(tvEyeS3, "🎯 S3 (D21)\nTÂM GIỮA", s3, true);
                    updateEyeBox(tvEyeS4, "S4 (D22)\nPHẢI GIỮA",  s4, false);
                    updateEyeBox(tvEyeS5, "S5 (D23)\nPHẢI NGOÀI", s5, false);

                    if (tvLineCenteringStatus != null) {
                        if (s3 == 1 && s2 == 0 && s4 == 0) {
                            tvLineCenteringStatus.setText("✅ TÂM LINE ĐANG Ở CHÍNH GIỮA (S3 - D21) -> XE ĐI THẲNG");
                            tvLineCenteringStatus.setTextColor(Color.parseColor("#00FF9D"));
                        } else if (s1 == 1 || s2 == 1) {
                            tvLineCenteringStatus.setText("⬅️ VẠCH LỆCH BÊN TRÁI (S1/S2) -> BÁNH XE CĂN TRÁI VỀ GIỮA");
                            tvLineCenteringStatus.setTextColor(Color.parseColor("#FFE600"));
                        } else if (s4 == 1 || s5 == 1) {
                            tvLineCenteringStatus.setText("➡️ VẠCH LỆCH BÊN PHẢI (S4/S5) -> BÁNH XE CĂN PHẢI VỀ GIỮA");
                            tvLineCenteringStatus.setTextColor(Color.parseColor("#FFE600"));
                        } else {
                            tvLineCenteringStatus.setText("⚪ CHƯA THẤY VẠCH ĐEN (Đặt mắt giữa S3 - D21 lên vạch đen)");
                            tvLineCenteringStatus.setTextColor(Color.parseColor("#94A3B8"));
                        }
                    }

                    if (tvLineMissionStatus != null) {
                        String sVisual = String.format(Locale.getDefault(),
                                "5 Mắt: [%s %s %s %s %s]",
                                s1 == 1 ? "■" : "□",
                                s2 == 1 ? "■" : "□",
                                s3 == 1 ? "▲" : "△",
                                s4 == 1 ? "■" : "□",
                                s5 == 1 ? "■" : "□");
                        tvLineMissionStatus.setText((lineRun ? "⚡ ĐANG CHẠY | " : "Sẵn sàng | ") + sVisual);
                    }
                }
            }
        } catch (Exception ignored) {}
    }

    private void showIpSettingsDialog() {
        AlertDialog.Builder builder = new AlertDialog.Builder(this);
        LayoutInflater inflater = getLayoutInflater();
        View dialogView = inflater.inflate(R.layout.dialog_ip_settings, null);
        builder.setView(dialogView);

        EditText etIp = dialogView.findViewById(R.id.etIpAddress);
        EditText etPort = dialogView.findViewById(R.id.etPort);
        Button btnTestConn = dialogView.findViewById(R.id.btnTestConn);

        etIp.setText(espClient.getIpAddress());
        etPort.setText(String.valueOf(espClient.getPort()));

        AlertDialog dialog = builder.create();

        btnTestConn.setOnClickListener(v -> {
            String testIp = etIp.getText().toString().trim();
            int testPort = Integer.parseInt(etPort.getText().toString().trim());
            espClient.updateAddress(testIp, testPort);
            espClient.testConnection(new Esp32Client.CommandCallback() {
                @Override
                public void onSuccess(String command, String response) {
                    Toast.makeText(MainActivity.this, "Kết nối thành công!", Toast.LENGTH_SHORT).show();
                }

                @Override
                public void onError(String command, String errorMessage) {
                    Toast.makeText(MainActivity.this, "Không thể kết nối tới " + testIp, Toast.LENGTH_SHORT).show();
                }
            });
        });

        dialogView.findViewById(R.id.btnSaveIp).setOnClickListener(v -> {
            String newIp = etIp.getText().toString().trim();
            int newPort = Integer.parseInt(etPort.getText().toString().trim());
            preferences.edit().putString(KEY_IP, newIp).putInt(KEY_PORT, newPort).apply();
            espClient.updateAddress(newIp, newPort);
            tvIpAddress.setText(newIp);
            dialog.dismiss();
            Toast.makeText(this, "Đã lưu IP: " + newIp, Toast.LENGTH_SHORT).show();
        });

        dialog.show();
    }

    @Override
    protected void onDestroy() {
        super.onDestroy();
        isTelemetryRunning = false;
        telemetryHandler.removeCallbacksAndMessages(null);
        if (espClient != null) {
            espClient.shutdown();
        }
    }
}
