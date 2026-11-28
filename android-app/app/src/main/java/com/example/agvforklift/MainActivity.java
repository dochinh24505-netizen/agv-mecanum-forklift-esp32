package com.example.agvforklift;

import android.annotation.SuppressLint;
import android.content.SharedPreferences;
import android.graphics.Color;
import android.graphics.drawable.GradientDrawable;
import android.media.AudioManager;
import android.media.ToneGenerator;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.view.LayoutInflater;
import android.view.MotionEvent;
import android.view.View;
import android.widget.Button;
import android.widget.EditText;
import android.widget.LinearLayout;
import android.widget.SeekBar;
import android.widget.TextView;
import android.widget.Toast;

import androidx.appcompat.app.AlertDialog;
import androidx.appcompat.app.AppCompatActivity;

import org.json.JSONArray;
import org.json.JSONObject;

import java.util.Locale;

public class MainActivity extends AppCompatActivity {

    private static final String PREFS_NAME = "AgvForkliftPrefs";
    private static final String KEY_IP = "esp_ip";
    private static final String KEY_PORT = "esp_port";

    private static final String DEFAULT_IP = "192.168.4.1";
    private static final int DEFAULT_PORT = 80;

    // White & Royal Blue Modern HMI Color Tokens
    private static final int COLOR_WHITE         = Color.parseColor("#FFFFFF");
    private static final int COLOR_NAVY_DARK     = Color.parseColor("#0F172A");
    private static final int COLOR_SLATE_MUTED   = Color.parseColor("#64748B");
    private static final int COLOR_BLUE_PRIMARY  = Color.parseColor("#0D6EFD");
    private static final int COLOR_GREEN_OK      = Color.parseColor("#15803D");
    private static final int COLOR_GREEN_DOT     = Color.parseColor("#16A34A");
    private static final int COLOR_AMBER_WARN    = Color.parseColor("#D97706");
    private static final int COLOR_RED_DANGER    = Color.parseColor("#DC2626");

    private Esp32Client espClient;
    private SharedPreferences preferences;
    private final Handler telemetryHandler = new Handler(Looper.getMainLooper());
    private boolean isTelemetryRunning = false;

    // UI Header & Bottom Bar
    private View viewStatusDot;
    private TextView tvIpAddress;
    private TextView tvStatusText;
    private TextView tvBottomIcon;
    private TextView tvBottomStatusBar;
    private Button btnTabCruise, btnTabLine, btnTabForklift, btnTabTrain;
    private Button btnEmergencyStop;
    private LinearLayout layoutConnectionStatus;

    // UI Switchable 4 Full-Screen Views
    private LinearLayout layoutCruiseView;
    private LinearLayout layoutLineView;
    private LinearLayout layoutForkliftView;
    private LinearLayout layoutTrainView;

    // View 1: Cruise View (Home — 3 Columns White & Royal Blue)
    private LinearLayout panelMecanum;
    private Button btnForward, btnBackward;
    private Button btnStrafeLeft, btnStrafeRight;
    private Button btnRotateLeft, btnRotateRight;
    private Button btnDiagFL, btnDiagFR, btnDiagBL, btnDiagBR;
    private Button btnStopMove;

    private Button btnModeManual, btnModeAutoLine;
    private TextView tvSpeedDisplay;
    private Button btnSpeedVerySlow, btnSpeedSlow, btnSpeedMedium, btnSpeedFast;
    private Button btnCrPwr1, btnCrPwr2, btnCrPwr3;
    private SeekBar sbSpeed;
    private TextView tvLineMissionStatus;
    private Button btnQuickLineStart, btnQuickLineStop;
    private Button btnQuickArrive, btnQuickLiftGo, btnQuickUnloadGo;

    private LinearLayout layoutDistanceBox;
    private TextView tvDistIcon, tvBigDistance, tvRadarSafetyText;
    private Button btnServoScan;
    private Button btnQuickForkUp, btnQuickForkStop, btnQuickForkDown;
    private Button btnQuickHorn, btnQuickLight;

    // View 2: Dedicated Line Following Screen
    private TextView tvLineSelectedDist;
    private EditText etCustomMeters;
    private Button btnApplyCustomMeters;
    private Button btnDist1m, btnDist2m, btnDist3m, btnDist5m, btnDist10m, btnDistInf;

    private TextView tvLineSpeedDisplay;
    private Button btnLineSpdSlow, btnLineSpdStd, btnLineSpdMed, btnLineSpdFast;
    private SeekBar sbLineSpeed;

    private Button btnPolLow, btnPolHigh, btnPolAuto, btnInvertLineSteer;
    private Button btnLnPwr1, btnLnPwr2, btnLnPwr3;

    private TextView tvEyeS1, tvEyeS2, tvEyeS3, tvEyeS4, tvEyeS5;
    private TextView tvLineCenteringStatus;
    private TextView tvLineRadarFront, tvLineRadarLeftRight;
    private TextView tvLineDistanceProgress, tvLineScreenStatus;
    private Button btnLineStart, btnLineStop;
    private Button btnLineArrive, btnLineLiftGo, btnLineUnloadGo;

    // View 3: Forklift View - Docking Pad & BTS7960 Master Controls
    private Button btnForkForward, btnForkBackward;
    private Button btnForkStrafeLeft, btnForkStrafeRight;
    private Button btnForkRotateLeft, btnForkRotateRight;
    private Button btnForkDiagFL, btnForkDiagFR, btnForkDiagBL, btnForkDiagBR;
    private Button btnForkStopMove;

    private TextView tvForkStatusMaster;
    private Button btnMasterForkUp, btnMasterForkStop, btnMasterForkDown;
    private Button btnForkAutoLiftGo, btnForkAutoUnloadGo;
    private Button btnReturnCruise;

    // View 4: Train Hybrid View (3 Columns)
    private Button btnTrainHeadCruise, btnTrainHeadFork;
    private Button btnTrFwd, btnTrBack, btnTrStrafeL, btnTrStrafeR;
    private Button btnTrRotL, btnTrRotR, btnTrDiagFL, btnTrDiagFR, btnTrDiagBL, btnTrDiagBR;
    private Button btnTrStop, btnTrForkUp, btnTrForkDown;
    private TextView tvTrainEyesMini, tvTrainObsBanner;
    private Button btnTrainLineGo, btnTrainAutoCatch;
    private Button btnPwrEco, btnPwrStd, btnPwrTurbo;
    private Button btnTrainSlot1, btnTrainSlot2, btnTrainSlot3;
    private TextView tvTrainStatus, tvTrainStepsList;
    private Button btnTrainStart, btnTrainSave, btnTrainClear, btnTrainPlay, btnTrainLoopToggle, btnTrainStop;

    // App State
    private int currentSpeed = 60;
    private float selectedDistanceMeters = 0.0f;
    private int selectedLineSpeed = 35;
    private int selectedPolarityMode = 2;
    private boolean isSteerInverted = false;
    private int selectedTrainSlot = 1;
    private boolean isTrainHeadFork = false;
    private boolean isTrainLoopEnabled = false;
    private int currentPowerLevel = 1;
    private boolean isLightOn = false;
    private String lastRadarMsg = "";

    private ToneGenerator alarmToneGen;
    private long lastBeepTimeMs = 0;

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
        setupCruiseSpeedAndQuickControls();
        setupLineScreenControls();
        setupForkliftDockingControls();
        setupForkliftMasterControls();
        setupTrainScreenControls();

        switchToCruiseMode();
        startTelemetryPolling();
    }

    private void initViews() {
        // Header & Bottom Bar
        viewStatusDot = findViewById(R.id.viewStatusDot);
        tvIpAddress = findViewById(R.id.tvIpAddress);
        tvStatusText = findViewById(R.id.tvStatusText);
        tvBottomIcon = findViewById(R.id.tvBottomIcon);
        tvBottomStatusBar = findViewById(R.id.tvBottomStatusBar);
        btnTabCruise = findViewById(R.id.btnTabCruise);
        btnTabLine = findViewById(R.id.btnTabLine);
        btnTabForklift = findViewById(R.id.btnTabForklift);
        btnTabTrain = findViewById(R.id.btnTabTrain);
        btnEmergencyStop = findViewById(R.id.btnEmergencyStop);
        layoutConnectionStatus = findViewById(R.id.layoutConnectionStatus);

        setCircleBadge(viewStatusDot, COLOR_RED_DANGER);
        setBottomStatus("Sẵn sàng điều khiển", COLOR_NAVY_DARK, COLOR_GREEN_DOT, "✓");

        // 4 Main Screens
        layoutCruiseView = findViewById(R.id.layoutCruiseView);
        layoutLineView = findViewById(R.id.layoutLineView);
        layoutForkliftView = findViewById(R.id.layoutForkliftView);
        layoutTrainView = findViewById(R.id.layoutTrainView);

        // View 1: Cruise (Home)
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

        btnModeManual = findViewById(R.id.btnModeManual);
        btnModeAutoLine = findViewById(R.id.btnModeAutoLine);
        tvSpeedDisplay = findViewById(R.id.tvSpeedDisplay);
        btnSpeedVerySlow = findViewById(R.id.btnSpeedVerySlow);
        btnSpeedSlow = findViewById(R.id.btnSpeedSlow);
        btnSpeedMedium = findViewById(R.id.btnSpeedMedium);
        btnSpeedFast = findViewById(R.id.btnSpeedFast);
        btnCrPwr1 = findViewById(R.id.btnCrPwr1);
        btnCrPwr2 = findViewById(R.id.btnCrPwr2);
        btnCrPwr3 = findViewById(R.id.btnCrPwr3);
        sbSpeed = findViewById(R.id.sbSpeed);
        tvLineMissionStatus = findViewById(R.id.tvLineMissionStatus);
        btnQuickLineStart = findViewById(R.id.btnQuickLineStart);
        btnQuickLineStop = findViewById(R.id.btnQuickLineStop);
        btnQuickArrive = findViewById(R.id.btnQuickArrive);
        btnQuickLiftGo = findViewById(R.id.btnQuickLiftGo);
        btnQuickUnloadGo = findViewById(R.id.btnQuickUnloadGo);

        layoutDistanceBox = findViewById(R.id.layoutDistanceBox);
        tvDistIcon = findViewById(R.id.tvDistIcon);
        tvBigDistance = findViewById(R.id.tvBigDistance);
        tvRadarSafetyText = findViewById(R.id.tvRadarSafetyText);
        btnServoScan = findViewById(R.id.btnServoScan);

        btnQuickForkUp = findViewById(R.id.btnQuickForkUp);
        btnQuickForkStop = findViewById(R.id.btnQuickForkStop);
        btnQuickForkDown = findViewById(R.id.btnQuickForkDown);
        btnQuickHorn = findViewById(R.id.btnQuickHorn);
        btnQuickLight = findViewById(R.id.btnQuickLight);

        // View 2: Line Mode Screen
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
        btnLnPwr1 = findViewById(R.id.btnLnPwr1);
        btnLnPwr2 = findViewById(R.id.btnLnPwr2);
        btnLnPwr3 = findViewById(R.id.btnLnPwr3);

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
        btnLineArrive = findViewById(R.id.btnLineArrive);
        btnLineLiftGo = findViewById(R.id.btnLineLiftGo);
        btnLineUnloadGo = findViewById(R.id.btnLineUnloadGo);

        // View 3: Forklift Controls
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

        tvForkStatusMaster = findViewById(R.id.tvForkStatusMaster);
        btnMasterForkUp = findViewById(R.id.btnMasterForkUp);
        btnMasterForkStop = findViewById(R.id.btnMasterForkStop);
        btnMasterForkDown = findViewById(R.id.btnMasterForkDown);
        btnForkAutoLiftGo = findViewById(R.id.btnForkAutoLiftGo);
        btnForkAutoUnloadGo = findViewById(R.id.btnForkAutoUnloadGo);
        btnReturnCruise = findViewById(R.id.btnReturnCruise);

        // View 4: Train Hybrid Controls
        btnTrainHeadCruise = findViewById(R.id.btnTrainHeadCruise);
        btnTrainHeadFork = findViewById(R.id.btnTrainHeadFork);
        btnTrFwd = findViewById(R.id.btnTrFwd);
        btnTrBack = findViewById(R.id.btnTrBack);
        btnTrStrafeL = findViewById(R.id.btnTrStrafeL);
        btnTrStrafeR = findViewById(R.id.btnTrStrafeR);
        btnTrRotL = findViewById(R.id.btnTrRotL);
        btnTrRotR = findViewById(R.id.btnTrRotR);
        btnTrDiagFL = findViewById(R.id.btnTrDiagFL);
        btnTrDiagFR = findViewById(R.id.btnTrDiagFR);
        btnTrDiagBL = findViewById(R.id.btnTrDiagBL);
        btnTrDiagBR = findViewById(R.id.btnTrDiagBR);
        btnTrStop = findViewById(R.id.btnTrStop);
        btnTrForkUp = findViewById(R.id.btnTrForkUp);
        btnTrForkDown = findViewById(R.id.btnTrForkDown);
        tvTrainEyesMini = findViewById(R.id.tvTrainEyesMini);
        tvTrainObsBanner = findViewById(R.id.tvTrainObsBanner);
        btnTrainLineGo = findViewById(R.id.btnTrainLineGo);
        btnTrainAutoCatch = findViewById(R.id.btnTrainAutoCatch);
        btnPwrEco = findViewById(R.id.btnPwrEco);
        btnPwrStd = findViewById(R.id.btnPwrStd);
        btnPwrTurbo = findViewById(R.id.btnPwrTurbo);
        btnTrainSlot1 = findViewById(R.id.btnTrainSlot1);
        btnTrainSlot2 = findViewById(R.id.btnTrainSlot2);
        btnTrainSlot3 = findViewById(R.id.btnTrainSlot3);
        tvTrainStatus = findViewById(R.id.tvTrainStatus);
        tvTrainStepsList = findViewById(R.id.tvTrainStepsList);
        btnTrainStart = findViewById(R.id.btnTrainStart);
        btnTrainSave = findViewById(R.id.btnTrainSave);
        btnTrainClear = findViewById(R.id.btnTrainClear);
        btnTrainPlay = findViewById(R.id.btnTrainPlay);
        btnTrainLoopToggle = findViewById(R.id.btnTrainLoopToggle);
        btnTrainStop = findViewById(R.id.btnTrainStop);

        try {
            alarmToneGen = new ToneGenerator(AudioManager.STREAM_ALARM, 100);
        } catch (Exception ignored) {
            alarmToneGen = null;
        }
    }

    private void setCircleBadge(View view, int color) {
        if (view == null) return;
        GradientDrawable circle = new GradientDrawable();
        circle.setShape(GradientDrawable.OVAL);
        circle.setColor(color);
        view.setBackground(circle);
    }

    private void setTopTabSelected(Button btn, boolean selected) {
        if (btn == null) return;
        btn.setBackgroundResource(selected ? R.drawable.btn_tab_cyber_cruise : R.drawable.btn_tab_pill_inactive);
        btn.setTextColor(selected ? COLOR_WHITE : COLOR_NAVY_DARK);
    }

    private void setPillSelected(Button btn, boolean selected) {
        if (btn == null) return;
        btn.setBackgroundResource(selected ? R.drawable.btn_tag_selected : R.drawable.btn_tag_unselected);
        btn.setTextColor(selected ? COLOR_WHITE : COLOR_NAVY_DARK);
    }

    private void setSegmentSelected(Button btn, boolean selected) {
        if (btn == null) return;
        btn.setBackgroundResource(selected ? R.drawable.btn_tab_cyber_cruise : R.drawable.btn_tab_inactive);
        btn.setTextColor(selected ? COLOR_WHITE : COLOR_NAVY_DARK);
    }

    private void setBottomStatus(String text, int textColor, int badgeColor, String iconChar) {
        runOnUiThread(() -> {
            if (tvBottomStatusBar != null) {
                tvBottomStatusBar.setText(text);
                tvBottomStatusBar.setTextColor(textColor);
            }
            if (tvBottomIcon != null) {
                tvBottomIcon.setText(iconChar);
                setCircleBadge(tvBottomIcon, badgeColor);
            }
        });
    }

    private void setupEspClient(String ip, int port) {
        espClient = new Esp32Client(ip, port);
        tvIpAddress.setText(ip);

        espClient.setStatusCallback((isConnected, activeIp) -> runOnUiThread(() -> {
            int col = isConnected ? COLOR_GREEN_DOT : COLOR_RED_DANGER;
            setCircleBadge(viewStatusDot, col);
            tvStatusText.setText(isConnected ? R.string.status_connected : R.string.status_disconnected);
            tvStatusText.setTextColor(col);
            if (isConnected) {
                setBottomStatus("Sẵn sàng điều khiển (" + activeIp + ")", COLOR_NAVY_DARK, COLOR_GREEN_DOT, "✓");
            } else {
                setBottomStatus("Chưa kết nối Wi-Fi AGV_FORKLIFT_ROBOT (" + activeIp + ")", COLOR_RED_DANGER, COLOR_RED_DANGER, "!");
            }
        }));

        espClient.startHeartbeat();
    }

    private void setupTopBarListeners() {
        btnTabCruise.setOnClickListener(v -> switchToCruiseMode());
        if (btnTabLine != null) btnTabLine.setOnClickListener(v -> switchToLineModeScreen());
        btnTabForklift.setOnClickListener(v -> switchToForkliftMode());
        if (btnTabTrain != null) btnTabTrain.setOnClickListener(v -> switchToTrainMode());
        if (btnReturnCruise != null) btnReturnCruise.setOnClickListener(v -> switchToCruiseMode());

        layoutConnectionStatus.setOnClickListener(v -> showIpSettingsDialog());
        btnEmergencyStop.setOnClickListener(v -> triggerEmergencyStop());
    }

    // =========================================================================
    // CHUYỂN ĐỔI GIỮA 4 MÀN HÌNH: ĐIỀU KHIỂN | DÒ LINE | NÂNG HẠ | TRAIN
    // =========================================================================
    private void resetAllTabStyles() {
        setTopTabSelected(btnTabCruise, false);
        setTopTabSelected(btnTabLine, false);
        setTopTabSelected(btnTabForklift, false);
        setTopTabSelected(btnTabTrain, false);

        layoutCruiseView.setVisibility(View.GONE);
        layoutLineView.setVisibility(View.GONE);
        layoutForkliftView.setVisibility(View.GONE);
        if (layoutTrainView != null) layoutTrainView.setVisibility(View.GONE);
    }

    private void switchToCruiseMode() {
        resetAllTabStyles();
        layoutCruiseView.setVisibility(View.VISIBLE);
        setTopTabSelected(btnTabCruise, true);
        setSegmentSelected(btnModeManual, true);
        setSegmentSelected(btnModeAutoLine, false);

        sendCommand("MODE_CRUISE", "Sẵn sàng điều khiển");
    }

    private void switchToLineModeScreen() {
        resetAllTabStyles();
        layoutLineView.setVisibility(View.VISIBLE);
        setTopTabSelected(btnTabLine, true);

        sendCommand("MODE_LINE", "Chế độ Dò line 5 mắt & Né vật cản");
    }

    private void switchToForkliftMode() {
        resetAllTabStyles();
        layoutForkliftView.setVisibility(View.VISIBLE);
        setTopTabSelected(btnTabForklift, true);

        sendCommand("MODE_FORK", "Chế độ Nâng hạ (Đầu tiến = Đầu cần nâng)");
    }

    private void switchToTrainMode() {
        resetAllTabStyles();
        if (layoutTrainView != null) layoutTrainView.setVisibility(View.VISIBLE);
        setTopTabSelected(btnTabTrain, true);

        sendCommand("TRAIN_INFO:" + selectedTrainSlot, "Chế độ Train Hybrid (Slot " + selectedTrainSlot + ")");
    }

    // =========================================================================
    // VIEW 1: ĐIỀU KHIỂN CHÍNH (HOME — 3 CỘT TRẮNG XANH DƯƠNG)
    // =========================================================================
    private void setupCruiseMecanumControls() {
        setupTouchButton(btnForward, "CR_F", "S", "Đang tiến tới");
        setupTouchButton(btnBackward, "CR_B", "S", "Đang lùi lại");
        setupTouchButton(btnStrafeLeft, "CR_SL", "S", "Đang trượt ngang trái");
        setupTouchButton(btnStrafeRight, "CR_SR", "S", "Đang trượt ngang phải");
        setupTouchButton(btnRotateLeft, "CR_TL", "S", "Đang xoay trái tại chỗ");
        setupTouchButton(btnRotateRight, "CR_TR", "S", "Đang xoay phải tại chỗ");

        setupTouchButton(btnDiagFL, "CR_FL", "S", "Đang đi chéo tiến-trái");
        setupTouchButton(btnDiagFR, "CR_FR", "S", "Đang đi chéo tiến-phải");
        setupTouchButton(btnDiagBL, "CR_BL", "S", "Đang đi chéo lùi-trái");
        setupTouchButton(btnDiagBR, "CR_BR", "S", "Đang đi chéo lùi-phải");

        btnStopMove.setOnClickListener(v -> sendCommand("S", "Đã dừng bánh xe"));
    }

    @SuppressLint("ClickableViewAccessibility")
    private void setupCruiseSpeedAndQuickControls() {
        updateSpeedDisplay(currentSpeed);
        updateSpeedButtonsStyle(currentSpeed);

        if (btnSpeedVerySlow != null) btnSpeedVerySlow.setOnClickListener(v -> setSpeed(20));
        if (btnSpeedSlow != null) btnSpeedSlow.setOnClickListener(v -> setSpeed(35));
        if (btnSpeedMedium != null) btnSpeedMedium.setOnClickListener(v -> setSpeed(60));
        if (btnSpeedFast != null) btnSpeedFast.setOnClickListener(v -> setSpeed(90));

        if (sbSpeed != null) {
            sbSpeed.setProgress(currentSpeed);
            sbSpeed.setOnSeekBarChangeListener(new SeekBar.OnSeekBarChangeListener() {
                @Override
                public void onProgressChanged(SeekBar seekBar, int progress, boolean fromUser) {
                    currentSpeed = Math.max(15, progress);
                    updateSpeedDisplay(currentSpeed);
                    updateSpeedButtonsStyle(currentSpeed);
                }
                @Override public void onStartTrackingTouch(SeekBar seekBar) {}
                @Override public void onStopTrackingTouch(SeekBar seekBar) {
                    selectedLineSpeed = Math.min(85, currentSpeed);
                    if (sbLineSpeed != null) sbLineSpeed.setProgress(selectedLineSpeed);
                    updateLineSpeedUI();
                    sendCommand("SPEED:" + currentSpeed, "Đã đặt tốc độ " + currentSpeed + "%");
                }
            });
        }

        if (btnModeManual != null) {
            btnModeManual.setOnClickListener(v -> {
                setSegmentSelected(btnModeManual, true);
                setSegmentSelected(btnModeAutoLine, false);
                sendCommand("LINE_STOP", "Chế độ Lái tay");
            });
        }
        if (btnModeAutoLine != null) {
            btnModeAutoLine.setOnClickListener(v -> switchToLineModeScreen());
        }

        // Dò line nhanh trên cột giữa
        if (btnQuickLineStart != null) {
            btnQuickLineStart.setOnClickListener(v -> {
                String cmd = "LINE_START:0:" + selectedLineSpeed + ":" + selectedPolarityMode + ":1";
                setSegmentSelected(btnModeManual, false);
                setSegmentSelected(btnModeAutoLine, true);
                sendCommand(cmd, "Đang tự động dò line (" + selectedLineSpeed + "%)");
                Toast.makeText(this, "▶ Bắt đầu tự động dò line!", Toast.LENGTH_SHORT).show();
            });
        }
        if (btnQuickLineStop != null) {
            btnQuickLineStop.setOnClickListener(v -> {
                setSegmentSelected(btnModeManual, true);
                setSegmentSelected(btnModeAutoLine, false);
                sendCommand("LINE_STOP", "Đã dừng dò line");
                Toast.makeText(this, "■ Đã dừng dò line", Toast.LENGTH_SHORT).show();
            });
        }

        if (btnServoScan != null) {
            btnServoScan.setOnClickListener(v -> {
                sendCommand("SERVO_SCAN", "Đang quét siêu âm 3 hướng (Trái – Giữa – Phải)...");
                Toast.makeText(this, "Đang quét vật cản 3 hướng...", Toast.LENGTH_SHORT).show();
            });
        }
        bindPowerLevelButtons(btnCrPwr1, btnCrPwr2, btnCrPwr3);
        bindMissionStationButtons(btnQuickArrive, btnQuickLiftGo, btnQuickUnloadGo);

        // Nâng / Dừng / Hạ nhanh trên cột phải
        if (btnQuickForkUp != null) setupTouchButton(btnQuickForkUp, "U", "SU", "Đang nâng càng lên");
        if (btnQuickForkDown != null) setupTouchButton(btnQuickForkDown, "D", "SU", "Đang hạ càng xuống");
        if (btnQuickForkStop != null) btnQuickForkStop.setOnClickListener(v -> sendCommand("SU", "Đã dừng cơ cấu nâng hạ"));

        // Còi (giữ để kêu, thả tắt) & Đèn (bật/tắt)
        if (btnQuickHorn != null) {
            btnQuickHorn.setOnTouchListener((v, event) -> {
                int action = event.getAction();
                if (action == MotionEvent.ACTION_DOWN) {
                    btnQuickHorn.setBackgroundResource(R.drawable.btn_tag_selected);
                    btnQuickHorn.setTextColor(COLOR_WHITE);
                    sendCommand("HORN_ON", "Đang bấm còi cảnh báo");
                    return true;
                } else if (action == MotionEvent.ACTION_UP || action == MotionEvent.ACTION_CANCEL) {
                    btnQuickHorn.setBackgroundResource(R.drawable.btn_aux_horn);
                    btnQuickHorn.setTextColor(COLOR_NAVY_DARK);
                    sendCommand("HORN_OFF", "Sẵn sàng điều khiển");
                    return true;
                }
                return false;
            });
        }

        if (btnQuickLight != null) {
            btnQuickLight.setOnClickListener(v -> {
                isLightOn = !isLightOn;
                updateLightButtonUI();
                sendCommand("LIGHT_TOGGLE", isLightOn ? "Đã bật đèn tín hiệu" : "Đã tắt đèn tín hiệu");
            });
        }
    }

    private void updateLightButtonUI() {
        if (btnQuickLight == null) return;
        if (isLightOn) {
            btnQuickLight.setBackgroundResource(R.drawable.btn_tag_selected);
            btnQuickLight.setTextColor(COLOR_WHITE);
            btnQuickLight.setText("💡  Đèn: BẬT");
        } else {
            btnQuickLight.setBackgroundResource(R.drawable.btn_aux_light);
            btnQuickLight.setTextColor(COLOR_NAVY_DARK);
            btnQuickLight.setText("💡  Đèn");
        }
    }

    private void setSpeed(int speed) {
        currentSpeed = Math.max(15, Math.min(100, speed));
        if (sbSpeed != null) sbSpeed.setProgress(currentSpeed);
        updateSpeedDisplay(currentSpeed);
        updateSpeedButtonsStyle(currentSpeed);
        selectedLineSpeed = Math.min(85, currentSpeed);
        if (sbLineSpeed != null) sbLineSpeed.setProgress(selectedLineSpeed);
        updateLineSpeedUI();
        sendCommand("SPEED:" + currentSpeed, "Đã đặt tốc độ " + currentSpeed + "%");
    }

    private void updateSpeedDisplay(int speed) {
        if (tvSpeedDisplay != null) {
            tvSpeedDisplay.setText(String.format(Locale.getDefault(), "%d%%", speed));
        }
    }

    private void updateSpeedButtonsStyle(int speed) {
        setPillSelected(btnSpeedVerySlow, speed <= 26);
        setPillSelected(btnSpeedSlow, speed > 26 && speed <= 45);
        setPillSelected(btnSpeedMedium, speed > 45 && speed <= 75);
        setPillSelected(btnSpeedFast, speed > 75);
    }

    // =========================================================================
    // VIEW 2: CÀI ĐẶT CHƯƠNG TRÌNH & CHẠY DÒ LINE 5 MẮT + NÉ VẬT CẢN
    // =========================================================================
    private void setupLineScreenControls() {
        View.OnClickListener distPresetClick = v -> {
            int id = v.getId();
            if (id == R.id.btnDist1m) selectedDistanceMeters = 1.0f;
            else if (id == R.id.btnDist2m) selectedDistanceMeters = 2.0f;
            else if (id == R.id.btnDist3m) selectedDistanceMeters = 3.0f;
            else if (id == R.id.btnDist5m) selectedDistanceMeters = 5.0f;
            else if (id == R.id.btnDist10m) selectedDistanceMeters = 10.0f;
            else selectedDistanceMeters = 0.0f;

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

        if (btnApplyCustomMeters != null) {
            btnApplyCustomMeters.setOnClickListener(v -> {
                applyTypedMeters();
                Toast.makeText(this, "Đã đặt hành trình: " +
                        (selectedDistanceMeters > 0 ? selectedDistanceMeters + " mét" : "∞ Vô hạn"), Toast.LENGTH_SHORT).show();
            });
        }

        if (btnLineSpdSlow != null) btnLineSpdSlow.setOnClickListener(v -> setLineSpeed(20));
        if (btnLineSpdStd != null)  btnLineSpdStd.setOnClickListener(v -> setLineSpeed(35));
        if (btnLineSpdMed != null)  btnLineSpdMed.setOnClickListener(v -> setLineSpeed(50));
        if (btnLineSpdFast != null) btnLineSpdFast.setOnClickListener(v -> setLineSpeed(70));

        if (sbLineSpeed != null) {
            sbLineSpeed.setProgress(selectedLineSpeed);
            sbLineSpeed.setOnSeekBarChangeListener(new SeekBar.OnSeekBarChangeListener() {
                @Override
                public void onProgressChanged(SeekBar seekBar, int progress, boolean fromUser) {
                    selectedLineSpeed = Math.max(15, progress);
                    updateLineSpeedUI();
                }
                @Override public void onStartTrackingTouch(SeekBar seekBar) {}
                @Override public void onStopTrackingTouch(SeekBar seekBar) {
                    sendCommand("SPEED:" + selectedLineSpeed, "Tốc độ dò line: " + selectedLineSpeed + "%");
                }
            });
        }

        if (btnPolLow != null) {
            btnPolLow.setOnClickListener(v -> {
                selectedPolarityMode = 0;
                updatePolarityUI();
                sendCommand("LINE_POL_LOW", "Cảm biến line: Đen = 0 (LOW)");
            });
        }
        if (btnPolHigh != null) {
            btnPolHigh.setOnClickListener(v -> {
                selectedPolarityMode = 1;
                updatePolarityUI();
                sendCommand("LINE_POL_HIGH", "Cảm biến line: Đen = 1 (HIGH)");
            });
        }
        if (btnPolAuto != null) {
            btnPolAuto.setOnClickListener(v -> {
                selectedPolarityMode = 2;
                updatePolarityUI();
                sendCommand("LINE_POL_AUTO", "Cảm biến line: Tự động nhận diện");
            });
        }
        if (btnInvertLineSteer != null) {
            btnInvertLineSteer.setOnClickListener(v -> {
                isSteerInverted = !isSteerInverted;
                setPillSelected(btnInvertLineSteer, isSteerInverted);
                sendCommand("LINE_STEER_INV", isSteerInverted ? "Đã bật đảo hướng sửa lái" : "Hướng sửa lái mặc định");
                Toast.makeText(this, isSteerInverted ? "Đã bật đảo chiều sửa lái Trái/Phải" : "Chiều sửa lái Mặc định", Toast.LENGTH_SHORT).show();
            });
        }

        if (btnLineStart != null) {
            btnLineStart.setOnClickListener(v -> {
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
                String distLabel = (selectedDistanceMeters > 0) ? (distArg + " mét") : "∞ Vô hạn";

                sendCommand(cmd, "Đang dò line (" + distLabel + " | " + selectedLineSpeed + "%)");
                if (tvLineScreenStatus != null) {
                    tvLineScreenStatus.setText("▶ Đang dò line: " + distLabel + " | Tốc độ " + selectedLineSpeed + "% | Né vật cản ≤ 28 cm");
                    tvLineScreenStatus.setTextColor(COLOR_BLUE_PRIMARY);
                }
                Toast.makeText(this, "▶ Bắt đầu chạy dò line (" + distLabel + ")", Toast.LENGTH_SHORT).show();
            });
        }

        bindMissionStationButtons(btnLineArrive, btnLineLiftGo, btnLineUnloadGo);
        bindPowerLevelButtons(btnLnPwr1, btnLnPwr2, btnLnPwr3);

        if (btnLineStop != null) {
            btnLineStop.setOnClickListener(v -> {
                sendCommand("LINE_STOP", "Đã dừng chế độ dò line");
                if (tvLineScreenStatus != null) {
                    tvLineScreenStatus.setText("■ Đã dừng dò line – sẵn sàng cài đặt hành trình mới");
                    tvLineScreenStatus.setTextColor(COLOR_AMBER_WARN);
                }
                Toast.makeText(this, "■ Đã dừng dò line", Toast.LENGTH_SHORT).show();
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
                if (val <= 0.0f) selectedDistanceMeters = 0.0f;
                else selectedDistanceMeters = Math.max(0.5f, Math.min(999.0f, val));
            } catch (Exception e) {
                selectedDistanceMeters = 0.0f;
            }
        }
        updateLineDistanceSelectionUI();
    }

    private void updateLineDistanceSelectionUI() {
        setPillSelected(btnDist1m,  Math.abs(selectedDistanceMeters - 1.0f) < 0.05f);
        setPillSelected(btnDist2m,  Math.abs(selectedDistanceMeters - 2.0f) < 0.05f);
        setPillSelected(btnDist3m,  Math.abs(selectedDistanceMeters - 3.0f) < 0.05f);
        setPillSelected(btnDist5m,  Math.abs(selectedDistanceMeters - 5.0f) < 0.05f);
        setPillSelected(btnDist10m, Math.abs(selectedDistanceMeters - 10.0f) < 0.05f);
        setPillSelected(btnDistInf, selectedDistanceMeters <= 0.0f);

        if (tvLineSelectedDist != null) {
            if (selectedDistanceMeters <= 0.0f) {
                tvLineSelectedDist.setText("Quãng đường: ∞ Vô hạn (Chạy liên tục)");
            } else {
                tvLineSelectedDist.setText(String.format(Locale.US, "Quãng đường: %.1f mét (Đủ cự ly tự dừng)", selectedDistanceMeters));
            }
        }
    }

    private void setLineSpeed(int spd) {
        selectedLineSpeed = Math.max(15, Math.min(100, spd));
        if (sbLineSpeed != null) sbLineSpeed.setProgress(selectedLineSpeed);
        updateLineSpeedUI();
        sendCommand("SPEED:" + selectedLineSpeed, "Tốc độ dò line: " + selectedLineSpeed + "%");
    }

    private void updateLineSpeedUI() {
        if (tvLineSpeedDisplay != null) {
            String desc;
            if (selectedLineSpeed <= 26) desc = "Rất chậm – bám cua cực chắc";
            else if (selectedLineSpeed <= 42) desc = "Chậm – bám line PID chuẩn nhất";
            else if (selectedLineSpeed <= 60) desc = "Vừa – tốc độ hành trình";
            else desc = "Nhanh – đường thẳng dài";
            tvLineSpeedDisplay.setText(String.format(Locale.getDefault(), "Tốc độ dò line: %d%% (%s)", selectedLineSpeed, desc));
        }
        setPillSelected(btnLineSpdSlow, selectedLineSpeed <= 26);
        setPillSelected(btnLineSpdStd,  selectedLineSpeed > 26 && selectedLineSpeed <= 42);
        setPillSelected(btnLineSpdMed,  selectedLineSpeed > 42 && selectedLineSpeed <= 60);
        setPillSelected(btnLineSpdFast, selectedLineSpeed > 60);
    }

    private void updatePolarityUI() {
        setPillSelected(btnPolLow,  selectedPolarityMode == 0);
        setPillSelected(btnPolHigh, selectedPolarityMode == 1);
        setPillSelected(btnPolAuto, selectedPolarityMode == 2);
    }

    // =========================================================================
    // VIEW 3: FORKLIFT MODE (TIỀN TỐ FK_ ĐẢM BẢO 100% ĐẦU TIẾN = CẦN NÂNG)
    // =========================================================================
    private void setupForkliftDockingControls() {
        setupTouchButton(btnForkForward, "FK_F", "S", "Đang tiến xỏ càng vào pallet");
        setupTouchButton(btnForkBackward, "FK_B", "S", "Đang lùi rút càng khỏi pallet");
        setupTouchButton(btnForkStrafeLeft, "FK_SL", "S", "Đang rê trái căn tim pallet");
        setupTouchButton(btnForkStrafeRight, "FK_SR", "S", "Đang rê phải căn tim pallet");
        setupTouchButton(btnForkRotateLeft, "FK_TL", "S", "Đang xoay căn trái");
        setupTouchButton(btnForkRotateRight, "FK_TR", "S", "Đang xoay căn phải");

        setupTouchButton(btnForkDiagFL, "FK_FL", "S", "Đang xỏ lệch trái");
        setupTouchButton(btnForkDiagFR, "FK_FR", "S", "Đang xỏ lệch phải");
        setupTouchButton(btnForkDiagBL, "FK_BL", "S", "Đang rút lệch trái");
        setupTouchButton(btnForkDiagBR, "FK_BR", "S", "Đang rút lệch phải");

        btnForkStopMove.setOnClickListener(v -> sendCommand("S", "Đã dừng bánh xe"));
    }

    private void setupForkliftMasterControls() {
        setupForkMasterButton(btnMasterForkUp, "U", "SU", "Đang nâng càng lên", "▲ Đang nâng càng lên...");
        setupForkMasterButton(btnMasterForkDown, "D", "SU", "Đang hạ càng xuống", "▼ Đang hạ càng xuống...");
        if (btnMasterForkStop != null) {
            btnMasterForkStop.setOnClickListener(v -> {
                if (tvForkStatusMaster != null) {
                    tvForkStatusMaster.setText("Trạng thái: Đã dừng (Động cơ đang khóa tự hãm)");
                    tvForkStatusMaster.setTextColor(COLOR_NAVY_DARK);
                }
                sendCommand("SU", "Đã dừng động cơ nâng hạ");
            });
        }
        bindMissionStationButtons(null, btnForkAutoLiftGo, btnForkAutoUnloadGo);
    }

    private void bindMissionStationButtons(View btnArrive, View btnLiftGo, View btnUnloadGo) {
        if (btnArrive != null) {
            btnArrive.setOnClickListener(v -> {
                sendCommand("LINE_ARRIVED", "Đã báo ĐẾN NƠI: quay chậm 180° chờ bốc hàng");
                Toast.makeText(this, "Đến nơi: xe đang quay chậm 180° sang đầu nâng...", Toast.LENGTH_SHORT).show();
            });
        }
        if (btnLiftGo != null) {
            btnLiftGo.setOnClickListener(v -> {
                sendCommand("LINE_LIFT_GO", "Đang nâng hàng chạm hành trình trên & dò line về điểm đầu...");
                Toast.makeText(this, "Nâng hàng lên đỉnh & tự dò line quay về...", Toast.LENGTH_SHORT).show();
            });
        }
        if (btnUnloadGo != null) {
            btnUnloadGo.setOnClickListener(v -> {
                sendCommand("LINE_UNLOAD_GO", "Đang quay 180°, hạ chạm hành trình dưới & lùi ~0.5m rút càng...");
                Toast.makeText(this, "Trả hàng: quay 180°, hạ xuống đáy & lùi rút càng...", Toast.LENGTH_SHORT).show();
            });
        }
    }

    private void bindPowerLevelButtons(View btnP1, View btnP2, View btnP3) {
        if (btnP1 != null) {
            btnP1.setOnClickListener(v -> {
                currentPowerLevel = 0;
                updatePowerLevelUI();
                sendCommand("POWER_1", "Mức 1: 2 bánh dò line siêu mạnh, 2 bánh nâng bình thường");
            });
        }
        if (btnP2 != null) {
            btnP2.setOnClickListener(v -> {
                currentPowerLevel = 1;
                updatePowerLevelUI();
                sendCommand("POWER_2", "Mức 2: 4 bánh quay đều nhau");
            });
        }
        if (btnP3 != null) {
            btnP3.setOnClickListener(v -> {
                currentPowerLevel = 2;
                updatePowerLevelUI();
                sendCommand("POWER_3", "Mức 3: 2 bánh đầu nâng siêu mạnh, 2 bánh dò line bình thường");
            });
        }
    }

    // =========================================================================
    // VIEW 4: MÀN HÌNH TRAIN HYBRID (3 CỘT) & CHẠY LẠI CHƯƠNG TRÌNH FLASH
    // =========================================================================
    private void setupTrainScreenControls() {
        if (btnTrainHeadCruise != null) {
            btnTrainHeadCruise.setOnClickListener(v -> {
                isTrainHeadFork = false;
                updateTrainHeadUI();
                sendCommand("MODE_CRUISE", "Train: Chọn đầu cảm biến");
            });
        }
        if (btnTrainHeadFork != null) {
            btnTrainHeadFork.setOnClickListener(v -> {
                isTrainHeadFork = true;
                updateTrainHeadUI();
                sendCommand("MODE_FORK", "Train: Chọn đầu cần nâng");
            });
        }

        setupTrainMoveButton(btnTrFwd, "F", "Tiến");
        setupTrainMoveButton(btnTrBack, "B", "Lùi");
        setupTrainMoveButton(btnTrStrafeL, "SL", "Trượt trái");
        setupTrainMoveButton(btnTrStrafeR, "SR", "Trượt phải");
        setupTrainMoveButton(btnTrRotL, "TL", "Xoay trái");
        setupTrainMoveButton(btnTrRotR, "TR", "Xoay phải");
        setupTrainMoveButton(btnTrDiagFL, "FL", "Tiến-Trái");
        setupTrainMoveButton(btnTrDiagFR, "FR", "Tiến-Phải");
        setupTrainMoveButton(btnTrDiagBL, "BL", "Lùi-Trái");
        setupTrainMoveButton(btnTrDiagBR, "BR", "Lùi-Phải");
        if (btnTrStop != null) btnTrStop.setOnClickListener(v -> sendCommand("S", "Đã dừng bánh xe"));

        if (btnTrForkUp != null) setupTouchButton(btnTrForkUp, "U", "SU", "Train: Nâng càng");
        if (btnTrForkDown != null) setupTouchButton(btnTrForkDown, "D", "SU", "Train: Hạ càng");

        if (btnTrainSlot1 != null) btnTrainSlot1.setOnClickListener(v -> selectTrainSlot(1));
        if (btnTrainSlot2 != null) btnTrainSlot2.setOnClickListener(v -> selectTrainSlot(2));
        if (btnTrainSlot3 != null) btnTrainSlot3.setOnClickListener(v -> selectTrainSlot(3));

        if (btnTrainLineGo != null) {
            btnTrainLineGo.setOnClickListener(v -> {
                isTrainHeadFork = false;
                updateTrainHeadUI();
                sendCommand("TRAIN_LINE_GO", "Train: Đang tự động dò line & ghi nhớ");
                Toast.makeText(this, "⚡ Xe đang tự bám vạch đen & ghi vào chương trình Train!", Toast.LENGTH_SHORT).show();
            });
        }
        if (btnTrainAutoCatch != null) {
            btnTrainAutoCatch.setOnClickListener(v ->
                    sendCommand("TRAIN_CATCH_TOGGLE", "Đổi chế độ tự bắt line khi quay đầu"));
        }

        bindPowerLevelButtons(btnPwrEco, btnPwrStd, btnPwrTurbo);

        if (btnTrainStart != null) {
            btnTrainStart.setOnClickListener(v -> {
                sendCommand("TRAIN_START:" + selectedTrainSlot, "● Đang Train Hybrid Slot " + selectedTrainSlot);
                Toast.makeText(this, "● Đang Train Slot " + selectedTrainSlot + "! Bấm Tự dò line hoặc lái tay & nâng hạ, xong bấm Lưu lại.", Toast.LENGTH_LONG).show();
            });
        }
        if (btnTrainSave != null) {
            btnTrainSave.setOnClickListener(v -> {
                sendCommand("TRAIN_SAVE", "💾 Đã lưu chương trình vào Flash Slot " + selectedTrainSlot);
                Toast.makeText(this, "💾 Đã lưu chương trình vào Slot " + selectedTrainSlot + "!", Toast.LENGTH_SHORT).show();
            });
        }
        if (btnTrainClear != null) {
            btnTrainClear.setOnClickListener(v -> {
                sendCommand("TRAIN_CLEAR:" + selectedTrainSlot, "Đã xóa chương trình Slot " + selectedTrainSlot);
                Toast.makeText(this, "Đã xóa Slot " + selectedTrainSlot, Toast.LENGTH_SHORT).show();
            });
        }
        if (btnTrainLoopToggle != null) {
            btnTrainLoopToggle.setOnClickListener(v -> {
                isTrainLoopEnabled = !isTrainLoopEnabled;
                setPillSelected(btnTrainLoopToggle, isTrainLoopEnabled);
                btnTrainLoopToggle.setText(isTrainLoopEnabled ? "🔁\nLặp" : "🔁\n1 lần");
            });
        }
        if (btnTrainPlay != null) {
            btnTrainPlay.setOnClickListener(v -> {
                String cmd = "TRAIN_PLAY:" + selectedTrainSlot + (isTrainLoopEnabled ? ":1" : ":0");
                sendCommand(cmd, "▶ Đang chạy chương trình Slot " + selectedTrainSlot);
                Toast.makeText(this, "▶ Đang chạy Slot " + selectedTrainSlot + " (tự phanh & kêu bíp khi có vật cản)!", Toast.LENGTH_SHORT).show();
            });
        }
        if (btnTrainStop != null) {
            btnTrainStop.setOnClickListener(v -> {
                sendCommand("TRAIN_STOP", "■ Đã dừng chương trình Train");
                Toast.makeText(this, "■ Đã dừng chương trình", Toast.LENGTH_SHORT).show();
            });
        }

        updateTrainHeadUI();
        updateTrainSlotUI();
        updatePowerLevelUI();
    }

    private void updatePowerLevelUI() {
        setPillSelected(btnPwrEco,   currentPowerLevel == 0);
        setPillSelected(btnPwrStd,   currentPowerLevel == 1);
        setPillSelected(btnPwrTurbo, currentPowerLevel == 2);
        setPillSelected(btnCrPwr1,   currentPowerLevel == 0);
        setPillSelected(btnCrPwr2,   currentPowerLevel == 1);
        setPillSelected(btnCrPwr3,   currentPowerLevel == 2);
        setPillSelected(btnLnPwr1,   currentPowerLevel == 0);
        setPillSelected(btnLnPwr2,   currentPowerLevel == 1);
        setPillSelected(btnLnPwr3,   currentPowerLevel == 2);
    }

    @SuppressLint("ClickableViewAccessibility")
    private void setupTrainMoveButton(Button button, final String baseCmd, final String desc) {
        if (button == null) return;
        button.setOnTouchListener((v, event) -> {
            int action = event.getAction();
            if (action == MotionEvent.ACTION_DOWN) {
                String cmd = (isTrainHeadFork ? "FK_" : "CR_") + baseCmd;
                sendCommand(cmd, "Train: " + desc);
                return true;
            } else if (action == MotionEvent.ACTION_UP || action == MotionEvent.ACTION_CANCEL) {
                sendCommand("S", "Sẵn sàng điều khiển");
                return true;
            }
            return false;
        });
    }

    private void selectTrainSlot(int slot) {
        selectedTrainSlot = slot;
        updateTrainSlotUI();
        sendCommand("TRAIN_INFO:" + slot, "Chọn chương trình Slot " + slot);
    }

    private void updateTrainHeadUI() {
        setSegmentSelected(btnTrainHeadCruise, !isTrainHeadFork);
        setSegmentSelected(btnTrainHeadFork, isTrainHeadFork);
    }

    private void updateTrainSlotUI() {
        setPillSelected(btnTrainSlot1, selectedTrainSlot == 1);
        setPillSelected(btnTrainSlot2, selectedTrainSlot == 2);
        setPillSelected(btnTrainSlot3, selectedTrainSlot == 3);
    }

    @SuppressLint("ClickableViewAccessibility")
    private void setupForkMasterButton(Button button, final String pressCmd, final String releaseCmd,
                                       final String desc, final String activeText) {
        if (button == null) return;
        button.setOnTouchListener((v, event) -> {
            int action = event.getAction();
            if (action == MotionEvent.ACTION_DOWN) {
                if (tvForkStatusMaster != null) {
                    tvForkStatusMaster.setText(activeText);
                    tvForkStatusMaster.setTextColor(COLOR_BLUE_PRIMARY);
                }
                sendCommand(pressCmd, desc);
                return true;
            } else if (action == MotionEvent.ACTION_UP || action == MotionEvent.ACTION_CANCEL) {
                if (tvForkStatusMaster != null) {
                    tvForkStatusMaster.setText("Trạng thái: Sẵn sàng (Động cơ đang khóa tự hãm)");
                    tvForkStatusMaster.setTextColor(COLOR_NAVY_DARK);
                }
                sendCommand(releaseCmd, "Sẵn sàng điều khiển");
                return true;
            }
            return false;
        });
    }

    private void triggerEmergencyStop() {
        sendCommand("ESTOP", "");
        setBottomStatus("ĐÃ KÍCH HOẠT DỪNG KHẨN CẤP TOÀN BỘ!", COLOR_RED_DANGER, COLOR_RED_DANGER, "!");
        Toast.makeText(this, "⚠ Đã kích hoạt DỪNG KHẨN CẤP!", Toast.LENGTH_LONG).show();
    }

    @SuppressLint("ClickableViewAccessibility")
    private void setupTouchButton(Button button, final String pressCmd, final String releaseCmd, final String desc) {
        if (button == null) return;
        button.setOnTouchListener((v, event) -> {
            int action = event.getAction();
            if (action == MotionEvent.ACTION_DOWN) {
                sendCommand(pressCmd, desc);
                return true;
            } else if (action == MotionEvent.ACTION_UP || action == MotionEvent.ACTION_CANCEL) {
                sendCommand(releaseCmd, "Sẵn sàng điều khiển");
                return true;
            }
            return false;
        });
    }

    private void sendCommand(final String cmd, final String description) {
        if (description != null && !description.isEmpty()) {
            setBottomStatus(description, COLOR_NAVY_DARK, COLOR_GREEN_DOT, "✓");
        }
        if (espClient != null) {
            espClient.sendCommand(cmd, null);
        }
    }

    // =========================================================================
    // ĐỌC TELEMETRY THỜI GIAN THỰC TỪ ESP32 (5 MẮT LINE, SIÊU ÂM, TRAIN, ĐÈN)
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

    private void updateEyeBox(TextView tv, String label, int isBlack) {
        if (tv == null) return;
        if (isBlack == 1) {
            tv.setBackgroundResource(R.drawable.btn_tag_selected);
            tv.setTextColor(COLOR_WHITE);
            tv.setText(label + "\n● ĐEN");
        } else {
            tv.setBackgroundResource(R.drawable.btn_tag_unselected);
            tv.setTextColor(COLOR_NAVY_DARK);
            tv.setText(label + "\n○ Trắng");
        }
    }

    private void applyDistanceBoxStyle(int bgRes, int fgColor, String distStr, String statusStr) {
        if (layoutDistanceBox != null) layoutDistanceBox.setBackgroundResource(bgRes);
        if (tvDistIcon != null) tvDistIcon.setTextColor(fgColor);
        if (tvBigDistance != null) {
            tvBigDistance.setText(distStr);
            tvBigDistance.setTextColor(fgColor);
        }
        if (tvRadarSafetyText != null) {
            tvRadarSafetyText.setText(statusStr);
            tvRadarSafetyText.setTextColor(fgColor);
        }
    }

    private void parseStatusJson(String jsonStr) {
        try {
            if (jsonStr == null || !jsonStr.startsWith("{")) return;
            JSONObject json = new JSONObject(jsonStr);

            int dist = json.optInt("dist", 999);
            int servoAngle = json.optInt("servo", 90);
            boolean obstacle = json.optBoolean("obstacle", false);

            // 1. Khoảng cách HC-SR04 (Box xanh lá nhạt khi thoáng / hồng đỏ khi có vật cản!)
            if (dist > 0 && dist < 300) {
                String distText = dist + " cm";
                if (tvLineRadarFront != null) {
                    tvLineRadarFront.setText("📡 Vật cản trước: " + distText + " (Servo " + servoAngle + "°)");
                    tvLineRadarFront.setTextColor((dist <= 28 || obstacle) ? COLOR_RED_DANGER : COLOR_GREEN_OK);
                }

                if (dist <= 28 || obstacle) {
                    applyDistanceBoxStyle(R.drawable.box_distance_danger, COLOR_RED_DANGER,
                            distText, "Vật cản gần!");
                } else {
                    applyDistanceBoxStyle(R.drawable.box_distance_safe, COLOR_GREEN_OK,
                            distText, "Đường thông thoáng");
                }
            } else if (dist == 300) {
                applyDistanceBoxStyle(R.drawable.box_distance_safe, COLOR_GREEN_OK,
                        ">300 cm", "Đường thông thoáng");
                if (tvLineRadarFront != null) {
                    tvLineRadarFront.setText("📡 Vật cản trước: >300 cm (Đường trống)");
                    tvLineRadarFront.setTextColor(COLOR_GREEN_OK);
                }
            } else {
                applyDistanceBoxStyle(R.drawable.box_distance_idle, COLOR_SLATE_MUTED,
                        "-- cm", "Chưa nhận HC-SR04");
                if (tvLineRadarFront != null) {
                    tvLineRadarFront.setText("📡 Vật cản trước: Chưa nhận xung Echo");
                    tvLineRadarFront.setTextColor(COLOR_SLATE_MUTED);
                }
            }

            // 2. Kết quả quét Servo Trái / Phải
            int distL = json.optInt("distL", 999);
            int distR = json.optInt("distR", 999);
            String strL = (distL > 0 && distL < 999) ? (distL + " cm") : "--";
            String strR = (distR > 0 && distR < 999) ? (distR + " cm") : "--";
            if (tvLineRadarLeftRight != null) {
                tvLineRadarLeftRight.setText("Trái: " + strL + " | Phải: " + strR);
            }

            // 3. Đồng bộ trạng thái Đèn tín hiệu
            if (json.has("light")) {
                boolean espLight = json.optBoolean("light", false);
                if (espLight != isLightOn) {
                    isLightOn = espLight;
                    updateLightButtonUI();
                }
            }

            // 4. Tiến độ & trạng thái Dò Line
            double lineDist = json.optDouble("lineDist", 0.0);
            double lineTarget = json.optDouble("lineTarget", 0.0);
            String lineStateStr = json.optString("lineState", "");
            boolean lineRun = json.optBoolean("lineRun", false);
            String missionStage = json.optString("missionStage", "IDLE");
            double savedDist = json.optDouble("savedDist", 0.0);
            double returnDist = json.optDouble("returnDist", 0.0);

            if (layoutCruiseView.getVisibility() == View.VISIBLE) {
                setSegmentSelected(btnModeManual, !lineRun);
                setSegmentSelected(btnModeAutoLine, lineRun);
            }

            if (tvLineDistanceProgress != null) {
                String targetTxt;
                if (lineTarget > 0.05) {
                    targetTxt = String.format(Locale.US, "%.1f m", lineTarget);
                } else if (("RETURNING".equals(missionStage) || "WAIT_UNLOAD".equals(missionStage)) && savedDist > 0.01) {
                    targetTxt = String.format(Locale.US, "%.2f m (Nhớ)", savedDist);
                } else {
                    targetTxt = "∞ Nhớ hành trình";
                }
                tvLineDistanceProgress.setText(String.format(Locale.US,
                        "📏 Hành trình đã đi: %.2f m / Mục tiêu: %s", lineDist, targetTxt));
            }
            if (tvLineScreenStatus != null && !lineStateStr.isEmpty()) {
                tvLineScreenStatus.setText(lineStateStr);
                tvLineScreenStatus.setTextColor(lineRun ? COLOR_BLUE_PRIMARY : COLOR_SLATE_MUTED);
            }

            // 5. Trạng thái TRAIN HYBRID, lực motor 3kg & Phanh vật cản BÍP-BÍP
            int pwrLvl = json.optInt("powerLevel", 1);
            if (pwrLvl != currentPowerLevel) {
                currentPowerLevel = pwrLvl;
                updatePowerLevelUI();
            }

            boolean trainRec = json.optBoolean("trainRec", false);
            boolean trainLineRec = json.optBoolean("trainLineRec", false);
            boolean trainAutoCatch = json.optBoolean("trainAutoCatch", true);
            boolean trainPlay = json.optBoolean("trainPlay", false);
            boolean trainObsPaused = json.optBoolean("trainObsPaused", false);
            String trainStat = json.optString("trainStatus", "");
            String trainLst = json.optString("trainList", "");

            if (btnTrainAutoCatch != null) {
                btnTrainAutoCatch.setText(trainAutoCatch ? "🎯 Tự bắt line khi quay đầu: BẬT" : "⚪ Tự bắt line khi quay đầu: TẮT");
                setPillSelected(btnTrainAutoCatch, trainAutoCatch);
            }
            if (btnTrainLineGo != null) {
                btnTrainLineGo.setText(trainLineRec ? "⚡ Đang tự dò line & ghi nhớ..." : "⚡ Tự dò line (Ghi Train)");
            }

            if (tvTrainObsBanner != null) {
                tvTrainObsBanner.setVisibility(trainObsPaused ? View.VISIBLE : View.GONE);
                if (trainObsPaused) {
                    tvTrainObsBanner.setText("🚨 VẬT CẢN TRƯỚC MẶT (" + dist + " cm) -> PHANH KHẨN & BÍP BÍP!");
                }
            }
            if (trainObsPaused && alarmToneGen != null) {
                long nowMs = System.currentTimeMillis();
                if (nowMs - lastBeepTimeMs >= 420) {
                    lastBeepTimeMs = nowMs;
                    try {
                        alarmToneGen.startTone(ToneGenerator.TONE_CDMA_ALERT_CALL_GUARD, 180);
                    } catch (Exception ignored) {}
                }
            }

            if (tvTrainStatus != null && !trainStat.isEmpty()) {
                tvTrainStatus.setText(trainStat);
                if (trainObsPaused || trainRec) tvTrainStatus.setTextColor(COLOR_RED_DANGER);
                else if (trainPlay) tvTrainStatus.setTextColor(COLOR_BLUE_PRIMARY);
                else tvTrainStatus.setTextColor(COLOR_NAVY_DARK);
            }
            if (tvTrainStepsList != null && !trainLst.isEmpty()) {
                tvTrainStepsList.setText(trainLst);
            }
            if (json.has("slotCounts")) {
                JSONArray sc = json.getJSONArray("slotCounts");
                if (sc.length() == 3) {
                    if (btnTrainSlot1 != null) btnTrainSlot1.setText("CT 1 (" + sc.getInt(0) + ")");
                    if (btnTrainSlot2 != null) btnTrainSlot2.setText("CT 2 (" + sc.getInt(1) + ")");
                    if (btnTrainSlot3 != null) btnTrainSlot3.setText("CT 3 (" + sc.getInt(2) + ")");
                }
            }

            // Thanh trạng thái chân trang
            if (trainObsPaused) {
                setBottomStatus("VẬT CẢN TRƯỚC MẶT (" + dist + " cm) — ĐÃ PHANH KHẨN & KÊU BÍP BÍP!",
                        COLOR_RED_DANGER, COLOR_RED_DANGER, "!");
            } else if (trainRec) {
                setBottomStatus("Đang ghi chương trình Train Slot " + selectedTrainSlot + (trainLineRec ? " (Tự dò line)" : ""),
                        COLOR_RED_DANGER, COLOR_RED_DANGER, "●");
            } else if (trainPlay) {
                setBottomStatus(trainStat.isEmpty() ? "Đang chạy chương trình Train Slot " + selectedTrainSlot : trainStat,
                        COLOR_BLUE_PRIMARY, COLOR_BLUE_PRIMARY, "▶");
            } else if ("TURNING_PICK".equals(missionStage)) {
                setBottomStatus("Đang quay chậm 180° chuyển đầu nâng (gặp line là dừng ngay)...",
                        COLOR_AMBER_WARN, COLOR_AMBER_WARN, "↻");
            } else if ("WAIT_LOAD".equals(missionStage)) {
                setBottomStatus("Đã xoay 180° thấy line! Xếp hàng & xỏ càng vào pallet rồi bấm 'Nâng hàng'",
                        COLOR_GREEN_OK, COLOR_GREEN_OK, "✓");
            } else if ("LIFTING".equals(missionStage)) {
                setBottomStatus("Đang nâng hàng lên chạm công tắc hành trình trên...",
                        COLOR_BLUE_PRIMARY, COLOR_BLUE_PRIMARY, "▲");
            } else if ("RETURNING".equals(missionStage)) {
                setBottomStatus("Đang mang hàng dò line về điểm đầu ("
                                + String.format(Locale.US, "đã về %.2f / %.2f m", returnDist, savedDist) + ") — Tới nơi bấm 'Trả hàng'",
                        COLOR_BLUE_PRIMARY, COLOR_BLUE_PRIMARY, "▶");
            } else if ("WAIT_UNLOAD".equals(missionStage)) {
                setBottomStatus("Đã về điểm đầu (~"
                                + String.format(java.util.Locale.US, "%.2f", savedDist) + " m) — Bấm 'Trả hàng' để hạ & lùi 0.5m",
                        COLOR_GREEN_OK, COLOR_GREEN_OK, "✓");
            } else if ("UNLOADING".equals(missionStage)) {
                setBottomStatus("Đang quay 180°, hạ chạm hành trình dưới & lùi ~0.5m rút hàng...",
                        COLOR_AMBER_WARN, COLOR_AMBER_WARN, "▼");
            } else if (lineRun || "WAIT_ARRIVE".equals(missionStage)) {
                setBottomStatus("Đang dò line (~"
                                + String.format(java.util.Locale.US, "%.2f", savedDist) + " m) — HC-SR04: "
                                + (dist < 300 ? dist + " cm" : ">300 cm") + " — Tới nơi bấm 'Đến nơi'",
                        COLOR_BLUE_PRIMARY, COLOR_BLUE_PRIMARY, "▶");
            }

            if (tvForkStatusMaster != null) {
                if ("WAIT_LOAD".equals(missionStage)) {
                    tvForkStatusMaster.setText("Đã quay 180°: Đẩy xe xỏ càng vào pallet rồi bấm NÂNG HÀNG");
                    tvForkStatusMaster.setTextColor(COLOR_GREEN_OK);
                } else if ("LIFTING".equals(missionStage)) {
                    tvForkStatusMaster.setText("Đang nâng hàng lên công tắc hành trình trên để quay về...");
                    tvForkStatusMaster.setTextColor(COLOR_BLUE_PRIMARY);
                } else if ("UNLOADING".equals(missionStage)) {
                    tvForkStatusMaster.setText("Đang quay 180°, hạ xuống hành trình dưới & lùi ~0.5m rút hàng...");
                    tvForkStatusMaster.setTextColor(COLOR_AMBER_WARN);
                }
            }

            // Tự đồng bộ chế độ Forklift nếu ESP32 vừa khởi động lại trong khi App đang mở tab Nâng hạ
            // (Không ép MODE_FORK khi xe đang nâng tự động hoặc dò line quay về sau lệnh Nâng hàng)
            String espMode = json.optString("mode", "CRUISE");
            boolean allowAutoForkSync = !trainPlay
                    && (!lineRun || "WAIT_LOAD".equals(missionStage))
                    && !"TURNING_PICK".equals(missionStage)
                    && !"LIFTING".equals(missionStage)
                    && !"RETURNING".equals(missionStage)
                    && !"UNLOADING".equals(missionStage);
            if (layoutForkliftView != null && layoutForkliftView.getVisibility() == View.VISIBLE
                    && !"FORKLIFT".equals(espMode) && allowAutoForkSync) {
                espClient.sendCommand("MODE_FORK", null);
            }

            String radarMsg = json.optString("radarMsg", "");
            if (!radarMsg.isEmpty() && !radarMsg.equals(lastRadarMsg)) {
                lastRadarMsg = radarMsg;
                setBottomStatus(radarMsg, COLOR_NAVY_DARK, COLOR_BLUE_PRIMARY, "◎");
            }

            // 6. Cập nhật 5 mắt cảm biến Dò line (S1=D34, S2=D35, S3=D36, S4=D22, S5=D23)
            if (json.has("s")) {
                JSONArray sArr = json.getJSONArray("s");
                if (sArr.length() == 5) {
                    int s1 = sArr.getInt(0);
                    int s2 = sArr.getInt(1);
                    int s3 = sArr.getInt(2);
                    int s4 = sArr.getInt(3);
                    int s5 = sArr.getInt(4);

                    updateEyeBox(tvEyeS1, "S1", s1);
                    updateEyeBox(tvEyeS2, "S2", s2);
                    updateEyeBox(tvEyeS3, "🎯 S3", s3);
                    updateEyeBox(tvEyeS4, "S4", s4);
                    updateEyeBox(tvEyeS5, "S5", s5);

                    if (tvLineCenteringStatus != null) {
                        if (s3 == 1 && s2 == 0 && s4 == 0) {
                            tvLineCenteringStatus.setText("✓ Tâm line ở chính giữa (S3 – D36) → Xe đi thẳng");
                            tvLineCenteringStatus.setTextColor(COLOR_GREEN_OK);
                        } else if (s1 == 1 || s2 == 1) {
                            tvLineCenteringStatus.setText("⬅ Vạch lệch trái (S1/S2) → Bánh xe căn trái về tâm");
                            tvLineCenteringStatus.setTextColor(COLOR_AMBER_WARN);
                        } else if (s4 == 1 || s5 == 1) {
                            tvLineCenteringStatus.setText("➡ Vạch lệch phải (S4/S5) → Bánh xe căn phải về tâm");
                            tvLineCenteringStatus.setTextColor(COLOR_AMBER_WARN);
                        } else {
                            tvLineCenteringStatus.setText("Đặt mắt giữa S3 (D36) lên vạch băng dính đen");
                            tvLineCenteringStatus.setTextColor(COLOR_SLATE_MUTED);
                        }
                    }

                    String sVisual = String.format(Locale.getDefault(),
                            "5 Mắt: [%s %s %s %s %s]",
                            s1 == 1 ? "■" : "□",
                            s2 == 1 ? "■" : "□",
                            s3 == 1 ? "▲" : "△",
                            s4 == 1 ? "■" : "□",
                            s5 == 1 ? "■" : "□");
                    if (tvLineMissionStatus != null) {
                        if ("TURNING_PICK".equals(missionStage)) {
                            tvLineMissionStatus.setText("↻ Quay 180° (" + sVisual + ")");
                        } else if ("WAIT_LOAD".equals(missionStage)) {
                            tvLineMissionStatus.setText("📦 Đợi bốc hàng • Bấm Nâng hàng");
                        } else if ("LIFTING".equals(missionStage)) {
                            tvLineMissionStatus.setText("▲ Đang nâng hàng (" + sVisual + ")");
                        } else if ("RETURNING".equals(missionStage)) {
                            tvLineMissionStatus.setText("⬅ Về điểm đầu (" + sVisual + ")");
                        } else if ("WAIT_UNLOAD".equals(missionStage)) {
                            tvLineMissionStatus.setText("🏁 Đã về đầu • Bấm Trả hàng");
                        } else if ("UNLOADING".equals(missionStage)) {
                            tvLineMissionStatus.setText("▼ Hạ & lùi 0.5m (" + sVisual + ")");
                        } else {
                            tvLineMissionStatus.setText(lineRun ? ("〰  Dò line (" + sVisual + ")") : "〰  Dò line");
                        }
                    }
                    if (tvTrainEyesMini != null) {
                        tvTrainEyesMini.setText(sVisual);
                        tvTrainEyesMini.setTextColor((s3 == 1) ? COLOR_GREEN_OK : COLOR_NAVY_DARK);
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
        if (dialog.getWindow() != null) {
            dialog.getWindow().setBackgroundDrawableResource(android.R.color.transparent);
        }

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
        if (alarmToneGen != null) {
            try { alarmToneGen.release(); } catch (Exception ignored) {}
            alarmToneGen = null;
        }
    }
}
