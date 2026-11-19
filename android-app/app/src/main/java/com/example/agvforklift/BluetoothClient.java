package com.example.agvforklift;

import android.annotation.SuppressLint;
import android.bluetooth.BluetoothAdapter;
import android.bluetooth.BluetoothDevice;
import android.bluetooth.BluetoothSocket;
import android.os.Handler;
import android.os.Looper;

import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.lang.reflect.Method;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import java.util.UUID;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/**
 * Quản lý kết nối Bluetooth SPP (Serial Port Profile) tới module HC-06 / HC-05
 * Tích hợp gửi lệnh điều khiển và nhận luồng dữ liệu Terminal thời gian thực từ STM32.
 */
public class BluetoothClient {

    private static final UUID SPP_UUID = UUID.fromString("00001101-0000-1000-8000-00805F9B34FB");

    public interface BluetoothListener {
        void onConnected(String deviceName, String deviceAddress);
        void onDisconnected(String reason);
        void onDataReceived(String data);
        void onError(String errorMessage);
    }

    private final BluetoothAdapter bluetoothAdapter;
    private BluetoothSocket socket;
    private InputStream inputStream;
    private OutputStream outputStream;

    private final ExecutorService executorService;
    private final Handler mainHandler;
    private BluetoothListener listener;

    private volatile boolean isConnected = false;
    private volatile boolean isReading = false;
    private String connectedDeviceName = "";
    private String connectedDeviceAddress = "";

    public BluetoothClient() {
        this.bluetoothAdapter = BluetoothAdapter.getDefaultAdapter();
        this.executorService = Executors.newFixedThreadPool(2);
        this.mainHandler = new Handler(Looper.getMainLooper());
    }

    public void setListener(BluetoothListener listener) {
        this.listener = listener;
    }

    public boolean isBluetoothSupported() {
        return bluetoothAdapter != null;
    }

    public boolean isBluetoothEnabled() {
        return bluetoothAdapter != null && bluetoothAdapter.isEnabled();
    }

    public boolean isConnected() {
        return isConnected && socket != null && socket.isConnected();
    }

    public String getConnectedDeviceName() {
        return connectedDeviceName;
    }

    public String getConnectedDeviceAddress() {
        return connectedDeviceAddress;
    }

    @SuppressLint("MissingPermission")
    public List<BluetoothDevice> getPairedDevices() {
        List<BluetoothDevice> devices = new ArrayList<>();
        if (bluetoothAdapter != null) {
            try {
                Set<BluetoothDevice> paired = bluetoothAdapter.getBondedDevices();
                if (paired != null) {
                    devices.addAll(paired);
                }
            } catch (SecurityException e) {
                if (listener != null) {
                    mainHandler.post(() -> listener.onError("Chưa cấp quyền Bluetooth trên điện thoại!"));
                }
            }
        }
        return devices;
    }

    @SuppressLint("MissingPermission")
    public void connect(BluetoothDevice device) {
        disconnect();

        executorService.execute(() -> {
            try {
                mainHandler.post(() -> {
                    if (listener != null) listener.onError("Đang kết nối tới " + device.getName() + "...");
                });

                // Hủy dò tìm trước khi kết nối để đảm bảo tốc độ và không nghẽn băng thông
                if (bluetoothAdapter != null && bluetoothAdapter.isDiscovering()) {
                    bluetoothAdapter.cancelDiscovery();
                }

                try {
                    socket = device.createRfcommSocketToServiceRecord(SPP_UUID);
                    socket.connect();
                } catch (IOException e1) {
                    // Fallback sử dụng reflection cho các dòng điện thoại kén Bluetooth SPP
                    try {
                        Method m = device.getClass().getMethod("createRfcommSocket", int.class);
                        socket = (BluetoothSocket) m.invoke(device, 1);
                        if (socket != null) {
                            socket.connect();
                        } else {
                            throw e1;
                        }
                    } catch (Exception e2) {
                        throw e1;
                    }
                }

                inputStream = socket.getInputStream();
                outputStream = socket.getOutputStream();

                isConnected = true;
                connectedDeviceName = device.getName() != null ? device.getName() : "Thiết bị Bluetooth";
                connectedDeviceAddress = device.getAddress();

                mainHandler.post(() -> {
                    if (listener != null) {
                        listener.onConnected(connectedDeviceName, connectedDeviceAddress);
                    }
                });

                startReadingLoop();

            } catch (Exception e) {
                disconnect();
                mainHandler.post(() -> {
                    if (listener != null) {
                        listener.onError("Kết nối thất bại: " + e.getMessage());
                    }
                });
            }
        });
    }

    private void startReadingLoop() {
        isReading = true;
        executorService.execute(() -> {
            byte[] buffer = new byte[512];
            int bytes;

            while (isReading && isConnected) {
                try {
                    if (inputStream != null && (bytes = inputStream.read(buffer)) > 0) {
                        final String text = new String(buffer, 0, bytes, StandardCharsets.UTF_8);
                        mainHandler.post(() -> {
                            if (listener != null) {
                                listener.onDataReceived(text);
                            }
                        });
                    }
                } catch (IOException e) {
                    if (isReading) {
                        disconnect();
                        mainHandler.post(() -> {
                            if (listener != null) {
                                listener.onDisconnected("Mất kết nối Bluetooth!");
                            }
                        });
                    }
                    break;
                }
            }
        });
    }

    public void send(String data) {
        if (!isConnected || outputStream == null) {
            if (listener != null) {
                listener.onError("Chưa kết nối Bluetooth!");
            }
            return;
        }

        executorService.execute(() -> {
            try {
                outputStream.write(data.getBytes(StandardCharsets.UTF_8));
                outputStream.flush();
            } catch (IOException e) {
                mainHandler.post(() -> {
                    if (listener != null) {
                        listener.onError("Gửi lệnh thất bại: " + e.getMessage());
                    }
                });
            }
        });
    }

    public void disconnect() {
        isReading = false;
        isConnected = false;

        try {
            if (inputStream != null) {
                inputStream.close();
                inputStream = null;
            }
            if (outputStream != null) {
                outputStream.close();
                outputStream = null;
            }
            if (socket != null) {
                socket.close();
                socket = null;
            }
        } catch (IOException ignored) {}

        mainHandler.post(() -> {
            if (listener != null && !connectedDeviceName.isEmpty()) {
                listener.onDisconnected("Đã ngắt kết nối");
                connectedDeviceName = "";
                connectedDeviceAddress = "";
            }
        });
    }
}
