# Pocket 3 Xbox Remote

Xboxワイヤレスコントローラーで DJI Osmo Pocket 3 のジンバル、ズーム、録画を操作するための ESP32-S3 用ファームウェアです。基板だけで動き、スマートフォンやパソコンは要りません。

*An ESP32-S3 firmware that lets an Xbox Wireless Controller drive a DJI Osmo Pocket 3 (gimbal, zoom, recording) on its own, with no phone or computer. English summary below.*

> **非公式のプロジェクトです。** DJI、Microsoft とは関係がなく、承認も受けていません。製品名は対応機種を示すためだけに使っています。カメラとの通信は公開されている解析結果に基づくもので、カメラのファームウェア更新で動かなくなる可能性があります。無保証です。自己責任でお使いください。

## できること

- 左スティックでパン・チルト、LT/RTでズーム、Bで録画、Yで正面へ戻す、Xで自撮り向きの切り替え
- 速さ4段階（LB/RB）、チルトのデッドエリア3段階（十字キー上下）
- Xboxボタンで即停止。コントローラーとの接続が切れたときも止まる
- 最後に使ったPocket 3を覚えて自動接続。初めてのカメラは、カメラの画面で承認してペアリング
- View＋Menuを3秒押すと、別のPocket 3に切り替え
- 通信が切れたときは自動で再接続（Wi-Fi、必要ならBluetoothから）。全部の電源を同時に入れても、カメラの起動を待ってつながる
- 処理が30秒以上止まったら、自動で再起動して接続し直す
- 基板のフルカラーLEDで接続状態を表示

操作の詳細は [docs/guide.html](docs/guide.html)（ブラウザで開く説明書）を見てください。

## 必要なもの

- ESP32-S3 の開発基板（Flash 8MB 以上）。動作確認は Freenove ESP32-S3（FNK0099B、Flash 8MB、PSRAM 8MB）で行いました。状態表示のLEDは GPIO48 のフルカラーLED（`RGB_BUILTIN`）を使います。
- Bluetooth LE 対応の Xbox Wireless Controller（Xbox Series X|S 用、または新しい Xbox One 用）
- DJI Osmo Pocket 3
- USB電源（充電器やモバイルバッテリー）

## ビルドと書き込み

Arduino IDE 2 または arduino-cli を使います。

1. ボードマネージャーで **esp32 by Espressif Systems 3.3.x** を入れます（3.3.10 で確認）。
2. ライブラリマネージャーで **NimBLE-Arduino 2.5.0** を入れます。
3. `pocket_remote` フォルダーを開き、ボードを **ESP32S3 Dev Module**、Flash Size を **8MB**、USB CDC On Boot を **Enabled** にして書き込みます。

arduino-cli の場合：

```bash
arduino-cli compile --fqbn esp32:esp32:esp32s3:FlashSize=8M,CDCOnBoot=cdc pocket_remote
```

```bash
arduino-cli upload --fqbn esp32:esp32:esp32s3:FlashSize=8M,CDCOnBoot=cdc -p /dev/cu.usbmodemXXXX pocket_remote
```

## 使い方

1. Pocket 3 とコントローラーの電源を入れ、基板をUSB電源につなぎます。
2. 初めてのコントローラーは、上部のペアリングボタンを長押しします。
3. 初めてのPocket 3は、カメラの画面に出るペアリングの確認を承認します。
4. LEDが緑に点灯したら操作できます。

| LED | 意味 |
|---|---|
| 青・ゆっくり点滅 | Pocket 3 を探している、または Bluetooth で接続中 |
| 青・速い点滅 | Pocket 3 の画面でペアリングを承認してください |
| 黄・点滅 | カメラの Wi-Fi に接続中 |
| 紫・点滅 | コントローラーが未接続 |
| 緑 | 操作できます |
| 赤 | 録画中 |
| 白・1秒 | カメラ切り替えを受け付けた |

## しくみ

- 基板は Bluetooth LE で Xbox コントローラーと Pocket 3 の両方につなぎます。
- Pocket 3 とは Bluetooth でペアリングし、カメラの Wi-Fi の名前とパスワードを受け取ります。続けてカメラの Wi-Fi に接続し、DUML（TCP 7001 と UDP 9004）でジンバルとズームを操作します。
- カメラの Wi-Fi パスワードは基板のメモリ（RAM）にだけ置き、保存も表示もしません。不揮発メモリに保存するのは、最後に使ったカメラの Bluetooth アドレスだけです。
- Xbox コントローラーのペアリング情報は、NimBLE の既定で3台分まで保存されます。

## シリアル（115200bps）

動作のログが出ます。試験用に次の入力を受け付けます。

- `!switch`：View＋Menu の長押しと同じく、カメラを切り替えます。
- 未接続のとき、1行目に Wi-Fi の名前、2行目にパスワードを送ると、その Wi-Fi に接続します（Bluetooth を使わない予備の方法）。

ログにはコントローラーやカメラの MAC アドレスが出ます。ログを公開するときは注意してください。

## 未確認の項目

- 別の Pocket 3 との初回ペアリング（カメラ画面での承認）
- 別のコントローラーへの切り替え
- 緑以外の LED の色

## 作者

作った人: あおのそら(@aono_sora)

本ファームウェアは、Codex（OpenAI）とClaude Code（Anthropic）を使って作成しました。

権利者の方で、公開すべきでないものがあるとお考えの場合は、Issue でお知らせください。

## 謝辞・ライセンス

Xbox 接続部分は [esp32-xbox-ble](https://github.com/CaptCanadaMan/esp32-xbox-ble) を元に変更したものです。Pocket 3 との通信は [lib-osmo-ble](https://github.com/yigitkonur/lib-osmo-ble) と [Kaze for DJI](https://github.com/brianmerchant/Kaze-for-DJI) を参考にしました。詳細は [THIRD_PARTY.md](THIRD_PARTY.md) にあります。

このリポジトリは [MIT License](LICENSE) です。

---

## English summary

- **What:** ESP32-S3 firmware. An Xbox Wireless Controller (BLE) controls a DJI Osmo Pocket 3: left stick pan/tilt, LT/RT zoom, B record, Y recenter, X selfie toggle, LB/RB speed (4 steps), D-pad up/down tilt dead zone, Xbox button instant stop, View+Menu (3 s) switch to another Pocket 3.
- **How:** The board pairs with the Pocket 3 over BLE and receives its Wi-Fi credentials (kept in RAM only), then joins the camera's Wi-Fi and sends DUML over TCP 7001 / UDP 9004. No phone or computer is needed.
- **Build:** Arduino-ESP32 core 3.3.x, NimBLE-Arduino 2.5.0, ESP32S3 Dev Module, 8 MB flash, USB CDC on boot.
- **Status LED (GPIO48):** blue = finding the camera, fast blue = approve pairing on the camera, yellow = joining Wi-Fi, purple = no controller, green = ready, red = recording.
- **Disclaimer:** Unofficial; not affiliated with or endorsed by DJI or Microsoft. Based on community reverse engineering; may break with camera firmware updates. No warranty.
- **Author:** Created by あおのそら (@aono_sora), with Codex (OpenAI) and Claude Code (Anthropic).
- **License:** MIT. Third-party notices in [THIRD_PARTY.md](THIRD_PARTY.md).
