package com.example.agvforklift;

import android.os.Handler;
import android.os.Looper;

import java.io.BufferedReader;
import java.io.InputStream;
import java.io.InputStreamReader;
import java.net.HttpURLConnection;
import java.net.URL;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/**
 * Quản lý kết nối mạng và gửi lệnh HTTP bất đồng bộ tới ESP32.
 */
public class Esp32Client {

    public interface CommandCallback {
        void onSuccess(String command, String response);
        void onError(String command, String errorMessage);
    }

    public interface StatusCallback {
        void onStatusChanged(boolean isConnected, String ip);
    }

    private String ipAddress;
    private int port;
    private final ExecutorService executorService;
    private final Handler mainHandler;
    private StatusCallback statusCallback;
    private boolean isHeartbeatRunning = false;
    private boolean lastConnectedState = false;

    public Esp32Client(String ipAddress, int port) {
        this.ipAddress = ipAddress;
        this.port = port;
        this.executorService = Executors.newFixedThreadPool(2);
        this.mainHandler = new Handler(Looper.getMainLooper());
    }

    public void updateAddress(String ipAddress, int port) {
        this.ipAddress = ipAddress;
        this.port = port;
    }

    public String getBaseUrl() {
        return "http://" + ipAddress + ":" + port;
    }

    public String getIpAddress() {
        return ipAddress;
    }

    public int getPort() {
        return port;
    }

    public boolean isConnected() {
        return lastConnectedState;
    }

    public void setStatusCallback(StatusCallback callback) {
        this.statusCallback = callback;
    }

    /**
     * Gửi lệnh điều khiển tới ESP32 theo dạng: http://<ip>:<port>/control?cmd=<command>
     */
    public void sendCommand(final String command, final CommandCallback callback) {
        executorService.execute(() -> {
            HttpURLConnection conn = null;
            try {
                String targetUrl = getBaseUrl() + "/control?cmd=" + command;
                URL url = new URL(targetUrl);
                conn = (HttpURLConnection) url.openConnection();
                conn.setRequestMethod("GET");
                conn.setRequestProperty("Connection", "close");
                conn.setConnectTimeout(2500); // 2.5s timeout chống mất kết nối ảo
                conn.setReadTimeout(2500);

                int responseCode = conn.getResponseCode();
                final String responseBody;

                if (responseCode == HttpURLConnection.HTTP_OK) {
                    InputStream in = conn.getInputStream();
                    BufferedReader reader = new BufferedReader(new InputStreamReader(in));
                    StringBuilder sb = new StringBuilder();
                    String line;
                    while ((line = reader.readLine()) != null) {
                        sb.append(line);
                    }
                    reader.close();
                    responseBody = sb.toString();
                    notifyConnectionState(true);
                } else {
                    responseBody = "HTTP " + responseCode;
                }

                if (callback != null) {
                    mainHandler.post(() -> callback.onSuccess(command, responseBody));
                }
            } catch (Exception e) {
                final String errorMsg = (e.getMessage() != null) ? e.getMessage() : "Mất kết nối";
                notifyConnectionState(false);
                if (callback != null) {
                    mainHandler.post(() -> callback.onError(command, errorMsg));
                }
            } finally {
                if (conn != null) {
                    conn.disconnect();
                }
            }
        });
    }

    /**
     * Kiểm tra nhanh kết nối với ESP32 (ping)
     */
    public void testConnection(final CommandCallback callback) {
        sendCommand("PING", callback);
    }

    /**
     * Bắt đầu tiến trình kiểm tra trạng thái kết nối định kỳ
     */
    public void startHeartbeat() {
        if (isHeartbeatRunning) return;
        isHeartbeatRunning = true;

        Runnable pingRunnable = new Runnable() {
            @Override
            public void run() {
                if (!isHeartbeatRunning) return;
                sendCommand("PING", null);
                mainHandler.postDelayed(this, 3000); // Kiểm tra mỗi 3 giây
            }
        };
        mainHandler.postDelayed(pingRunnable, 1000);
    }

    public void stopHeartbeat() {
        isHeartbeatRunning = false;
    }

    private void notifyConnectionState(final boolean isConnected) {
        if (lastConnectedState != isConnected) {
            lastConnectedState = isConnected;
            if (statusCallback != null) {
                mainHandler.post(() -> statusCallback.onStatusChanged(isConnected, ipAddress));
            }
        }
    }

    public void shutdown() {
        stopHeartbeat();
        executorService.shutdown();
    }
}
