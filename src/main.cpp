/**
 * DualShock 4 Controller via USB (Wired) - RP2350 (Pico 2)
 * 
 * PIO-USBを使用してDualShock 4を有線接続
 * 
 * 配線 (GPIO 0,1をUSB Hostとして使用):
 *   - GPIO 0  → D+ (緑)
 *   - GPIO 1  → D- (白)  ※1kΩ抵抗でGPIO0とGPIO1の間に接続推奨
 *   - VBUS    → 5V (赤)
 *   - GND     → GND (黒)
 * 
 * 使い方:
 *   1. DualShock 4をUSBケーブルでPico 2に接続
 *   2. コントローラーのPSボタンを押して起動
 */

#include <Arduino.h>
#include <Adafruit_TinyUSB.h>
#include "pio_usb.h"
#include "tusb.h"

// DualShock 4 HIDレポート構造体
struct DS4Report {
    uint8_t reportId;
    uint8_t lx, ly;           // 左スティック (0-255, 中央128)
    uint8_t rx, ry;           // 右スティック (0-255, 中央128)
    uint8_t buttons1;         // △○×□
    uint8_t buttons2;         // R3 L3 Options Share R2 L2 R1 L1
    uint8_t buttons3;         // Counter PS Touchpad
    uint8_t l2, r2;           // トリガーアナログ値 (0-255)
    // 以降省略
} __attribute__((packed));

// コントローラーデータ
struct DualShockData {
    int16_t lx, ly;       // 左スティック (-128 ~ 127)
    int16_t rx, ry;       // 右スティック (-128 ~ 127)
    uint8_t l2, r2;       // トリガー (0 ~ 255)
    
    bool cross, circle, square, triangle;
    bool l1, r1, l3, r3;
    bool share, options, ps, touchpad;
    bool up, down, left, right;
    bool select, start;
    bool connected;
};

DualShockData ds;
bool controllerConnected = false;
uint8_t devAddr = 0;
uint8_t instance = 0;

// SBDBT互換UART設定（TXのみ使用、デフォルト2400bps）。
// ピンは他と競合しないようにGPIO4(TX), GPIO5(RX)を使用。
#define SBDBT_SERIAL Serial1
#define SBDBT_BAUD   115200

// HIDレポート解析
void parseDS4Report(const uint8_t* report, uint16_t len) {
    if (len < 10) return;
    
    const DS4Report* r = (const DS4Report*)report;
    
    // スティック (0-255 → -128~127)
    ds.lx = (int16_t)r->lx - 128;
    ds.ly = (int16_t)r->ly - 128;
    ds.rx = (int16_t)r->rx - 128;
    ds.ry = (int16_t)r->ry - 128;
    
    // トリガー
    ds.l2 = r->l2;
    ds.r2 = r->r2;
    
    // ボタン (buttons1)
    ds.square   = r->buttons1 & 0x10;
    ds.cross    = r->buttons1 & 0x20;
    ds.circle   = r->buttons1 & 0x40;
    ds.triangle = r->buttons1 & 0x80;
    
    // 十字キー (buttons1下位4bit)
    uint8_t dpad = r->buttons1 & 0x0F;
    ds.up    = (dpad == 0 || dpad == 1 || dpad == 7);
    ds.right = (dpad == 1 || dpad == 2 || dpad == 3);
    ds.down  = (dpad == 3 || dpad == 4 || dpad == 5);
    ds.left  = (dpad == 5 || dpad == 6 || dpad == 7);
    
    // ボタン (buttons2)
    ds.l1      = r->buttons2 & 0x01;
    ds.r1      = r->buttons2 & 0x02;
    ds.l3      = r->buttons2 & 0x40;
    ds.r3      = r->buttons2 & 0x80;
    ds.share   = r->buttons2 & 0x10;
    ds.options = r->buttons2 & 0x20;
    ds.select  = ds.share;
    ds.start   = ds.options;
    
    // ボタン (buttons3)
    ds.ps       = r->buttons3 & 0x01;
    ds.touchpad = r->buttons3 & 0x02;

    ds.connected = true;
}

void printData() {
    Serial.printf("L(%4d,%4d) R(%4d,%4d) L2:%3d R2:%3d | ",
                  ds.lx, ds.ly, ds.rx, ds.ry, ds.l2, ds.r2);
    
    if (ds.cross)    Serial.print("X ");
    if (ds.circle)   Serial.print("O ");
    if (ds.square)   Serial.print("[] ");
    if (ds.triangle) Serial.print("/\\ ");
    if (ds.l1) Serial.print("L1 ");
    if (ds.r1) Serial.print("R1 ");
    if (ds.l3) Serial.print("L3 ");
    if (ds.r3) Serial.print("R3 ");
    if (ds.up)    Serial.print("U ");
    if (ds.down)  Serial.print("D ");
    if (ds.left)  Serial.print("L ");
    if (ds.right) Serial.print("R ");
    if (ds.ps)    Serial.print("PS ");
    
    Serial.println();
}

// SBDBT互換パケットを生成してUART送信
void sendSBDBTPacket() {
    // ボタンビット生成
    uint8_t btn1 = 0;
    btn1 |= (ds.select ? 0x01 : 0);
    btn1 |= (ds.l3     ? 0x02 : 0);
    btn1 |= (ds.r3     ? 0x04 : 0);
    btn1 |= (ds.start  ? 0x08 : 0);
    btn1 |= (ds.up     ? 0x10 : 0);
    btn1 |= (ds.right  ? 0x20 : 0);
    btn1 |= (ds.down   ? 0x40 : 0);
    btn1 |= (ds.left   ? 0x80 : 0);

    uint8_t btn2 = 0;
    btn2 |= (ds.l2       ? 0x01 : 0);
    btn2 |= (ds.r2       ? 0x02 : 0);
    btn2 |= (ds.l1       ? 0x04 : 0);
    btn2 |= (ds.r1       ? 0x08 : 0);
    btn2 |= (ds.triangle ? 0x10 : 0);
    btn2 |= (ds.circle   ? 0x20 : 0);
    btn2 |= (ds.cross    ? 0x40 : 0);
    btn2 |= (ds.square   ? 0x80 : 0);

    // TEXNITIS_PS3互換: 0-127, 中央64
    auto clamp7 = [](int v) -> uint8_t {
        if (v < -128) v = -128;
        if (v > 127) v = 127;
        return (uint8_t)((v + 128) >> 1);  // -128..127 -> 0..127
    };

    uint8_t lx = clamp7(ds.lx);
    uint8_t ly = clamp7(ds.ly);
    uint8_t rx = clamp7(ds.rx);
    uint8_t ry = clamp7(ds.ry);

    uint8_t packet[8];
    packet[0] = 0x80;
    packet[1] = btn1;
    packet[2] = btn2;
    packet[3] = lx;
    packet[4] = ly;
    packet[5] = rx;
    packet[6] = ry;
    uint8_t sum = btn1 + btn2 + rx + ry + lx + ly;
    packet[7] = sum & 0x7F;

    SBDBT_SERIAL.write(packet, sizeof(packet));
}

// TinyUSB Host HID コールバック
extern "C" {

void tuh_hid_mount_cb(uint8_t dev_addr, uint8_t idx, uint8_t const* desc_report, uint16_t desc_len) {
    Serial.printf("HID device mounted: addr=%d, instance=%d\n", dev_addr, idx);
    devAddr = dev_addr;
    instance = idx;
    controllerConnected = true;
    
    // レポート受信開始
    if (!tuh_hid_receive_report(dev_addr, idx)) {
        // SBDBT_SERIAL.println("Failed to request report");
    }
}

void tuh_hid_umount_cb(uint8_t dev_addr, uint8_t idx) {
    Serial.printf("HID device unmounted: addr=%d, instance=%d\n", dev_addr, idx);
    controllerConnected = false;
}

void tuh_hid_report_received_cb(uint8_t dev_addr, uint8_t idx, uint8_t const* report, uint16_t len) {
    parseDS4Report(report, len);
    sendSBDBTPacket();
    printData();
    
    // 次のレポート受信
    tuh_hid_receive_report(dev_addr, idx);
}

} // extern "C"

void setup() {
    // GPIO 4,5 をシリアル出力として使用 (USB Hostと干渉しないため)
    Serial.begin(115200);
    delay(1000);
    
    SBDBT_SERIAL.setTX(4);
    SBDBT_SERIAL.setRX(5);
    SBDBT_SERIAL.begin(SBDBT_BAUD);
    
    Serial.println("================================");
    Serial.println("DualShock 4 USB Host Demo (SBDBT compatible out)");
    Serial.println("================================");
    Serial.println("Connect DS4 with USB cable...");
    Serial.println("SBDBT UART -> TX=GPIO4, RX=GPIO5, 2400bps");
    Serial.println();
    
    // PIO-USB初期化
    pio_usb_configuration_t pio_cfg = PIO_USB_DEFAULT_CONFIG;
    pio_cfg.pin_dp = 0;  // D+ = GPIO 0
    
    tuh_configure(1, TUH_CFGID_RPI_PIO_USB_CONFIGURATION, &pio_cfg);
    tuh_init(1);
    
    // SBDBT_SERIAL.println("USB Host initialized!");
}

void loop() {
    tuh_task();  // TinyUSBタスク処理
}


