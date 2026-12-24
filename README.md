# ORPHE Core-Insole.py

ORPHE CORE / ORPHE INSOLE を Python（[bleak](https://github.com/hbldh/bleak)）で扱う SDK。

```python
import asyncio
from orphe_core_insole import OrpheCoreInsole

async def main():
    device = OrpheCoreInsole()                        # CORE / INSOLE をデバイス名で自動判別
    device.on('converted_acc', lambda acc: acc.print())
    device.on('pressure', lambda pressure: pressure.print())  # INSOLE のみ
    if await device.connect():
        await device.start_sensor_values_notification()
        await asyncio.sleep(10)
        await device.disconnect()

asyncio.run(main())
```

## 特長

- CORE / INSOLE を同じクラス・同じコールバックで扱える。デバイス差分は `orphe_core_insole/profiles/` だけにある
- 接続したデバイスの名前で CORE / INSOLE を自動判別（`INS` で始まれば INSOLE、`CR-*` か ORPHE の service UUID をアドバタイズするデバイスは CORE）

## 動作環境

- Python 3.10 以上
- bleak 0.22 以上（macOS / Windows / Linux）

## インストール

```bash
git clone https://github.com/Orphe-OSS/ORPHE-CORE-INSOLE.py.git
cd ORPHE-CORE-INSOLE.py
pip install -e .                  # サンプルも動かすなら pip install -e ".[examples]"
```

[uv](https://docs.astral.sh/uv/) を使う場合は `uv sync` でも入ります（uv は pip では入らないので、[別途インストール](https://docs.astral.sh/uv/getting-started/installation/)してください）。

## ORPHE-CORE.py / ORPHE-INSOLE.py からの移行

[ORPHE-CORE.py](https://github.com/Orphe-OSS/ORPHE-CORE.py) と [ORPHE-INSOLE.py](https://github.com/Orphe-OSS/ORPHE-INSOLE.py) は非推奨になります。既存のコードは、import を次のように変えると移行できます。

```python
# ORPHE-CORE.py: from orphe_core import Orphe
from orphe_core_insole.compat.orphe_core import Orphe

# ORPHE-INSOLE.py: from orphe_insole import Orphe
from orphe_core_insole.compat.orphe_insole import Orphe
```

## 開発

[uv](https://docs.astral.sh/uv/) を使う場合（uv は別途インストールしてください。[インストール方法](https://docs.astral.sh/uv/getting-started/installation/)）:

```bash
uv sync
uv run python -m unittest discover -s tests
uv run orphe-core-insole scan
```

pip だけの場合:

```bash
pip install -e .
python -m unittest discover -s tests
orphe-core-insole scan
```

テストは BLE なしで動きます（bleak の代わりに偽物のクライアントを使う）。

## コマンド

インストールすると `orphe-core-insole` コマンドが使えます（`python -m orphe_core_insole` でも同じ）。

```bash
orphe-core-insole scan                          # 周りの CORE / INSOLE を探す（--all で全デバイス）
orphe-core-insole info                          # device information を表示（INSOLE は圧力校正係数も）
orphe-core-insole set --acc 16 --gyro 2000      # 設定（CORE: --lr / --led-brightness / --led、INSOLE: --mount / --mode）
orphe-core-insole stream --csv out.csv          # センサー値を受信。受信数/秒と欠損を毎秒表示（--print でサンプルも表示。INSOLE の圧力は ADC 値と N）
orphe-core-insole stream --mode 3 --duration 10 # INSOLE の streaming mode を指定して 10 秒
orphe-core-insole fifo --csv out.csv            # FIFO で欠損なく収録（Ctrl+C か --duration で終了）
orphe-core-insole step                          # 歩行解析（INSOLE は --csv で 1 歩ずつ CSV に保存）
orphe-core-insole check                         # 実機確認（--write で設定の書き込みも確かめる）
```

どのサブコマンドも `--device core|insole|auto`（既定 auto）、`--address`、`--timeout`（スキャン秒数）を指定できます。
接続の経過と要約は標準エラー、`--print` のデータは標準出力に出ます。

## 使い方

### 接続と購読

```python
from orphe_core_insole import OrpheCoreInsole, core_profile, insole_profile

device = OrpheCoreInsole()                  # 自動判別
# device = OrpheCoreInsole(core_profile())  # CORE だけを探す
# device = OrpheCoreInsole(insole_profile())# INSOLE だけを探す

unsubscribe = device.on('quat', lambda quat: quat.print())
device.on('lost_data', lambda prev, cur: print(f"欠損 {prev} -> {cur}"))
device.on('disconnect', lambda: print("切断"))

await device.connect()              # 最初に見つかったデバイス
# await device.connect("XX:XX:...") # アドレス指定（scan() や examples/scan.py で確認）
device.kind                         # 'core' | 'insole'（接続前は 'auto'）

await device.start_sensor_values_notification()
...
unsubscribe()                       # 購読をやめる
await device.stop_sensor_values_notification()
await device.disconnect()
```

`on()` の戻り値を呼ぶか `off(event, callback)` で購読をやめます。

`connect()` は、接続の途中で切れたとき（サービス探索中の切断・タイムアウト）に `retries` 回（既定 2）まで接続し直します。それでも切れるときは例外を出さずに False を返します。

### イベント

| イベント | 引数 | デバイス |
|---|---|---|
| `acc` / `gyro` | `AccData` / `GyroData`（raw / 32768） | 両方 |
| `converted_acc` / `converted_gyro` | `AccData` [G] / `GyroData` [deg/s] | 両方 |
| `quat` | `QuatData` | 両方（INSOLE の streaming mode 3 は無し） |
| `pressure` | `PressureData`（6ch の ADC 値） | INSOLE |
| `converted_pressure` | `PressureData`（6ch の圧力 [N]。下の「圧力の換算」参照） | INSOLE |
| `gait` / `stride` / `pronation` / `quat_distance` | 歩行解析（`start_step_analysis_notification()`。INSOLE は下の `InsoleGait` がおすすめ。INSOLE の FW 20260924 以降のまとめた形式はこのイベントでは出ず、`InsoleGait` で受け取る） | 両方 |
| `sensor_values` | `SensorValuesPacket`（1 パケットぶんのサンプル。個別のイベントのあとに届く） | 両方 |
| `lost_data` | 直前と今回のシリアル番号（`start_sensor_values_notification()` のあとの最初のパケットでは出ない。`compat` の `Orphe` は公開版どおり 0 から比べる） | 両方 |
| `disconnect` | なし | 両方 |

1 パケットに入っている複数サンプルは、サンプルごとに `acc` → `converted_acc` → `gyro` → `converted_gyro` → `pressure` → `quat` の順で届きます。

### 設定

| メソッド | CORE | INSOLE |
|---|---|---|
| `read_device_information()` / `print_device_information()` | ○ | ○ |
| `set_acc_range(2 / 4 / 8 / 16)` | ○ | ○ |
| `set_gyro_range(250 / 500 / 1000 / 2000)` | ○ | ○ |
| `set_led(is_on, pattern)` / `set_led_brightness(0-255)` / `set_lr(0 / 1)` | ○ | - |
| `set_mount_position(0-3)` | ○ | ○ |
| `reset_attitude()`（姿勢のリセット） | ○ | - |
| `reset_analysis_logs()`（歩数などの解析ログのリセット） | ○ | ○ |
| `set_data_streaming_mode(1 / 3 / 4)` | - | ○ |
| `read_pressure_calibrations()` | - | ○ |

範囲外の値は `ValueError`、接続中のデバイスで使えないメソッドは `UnsupportedOperationError` になります。

書き込み直後の device information は、書いたコマンドをそのまま返すことがあります（CORE FW 20250508 で確認）。`read_device_information()` はエコーでなくなるまで最大約 1 秒読み直し、それでも変わらなければ `DeviceInformationEchoError` を出します。エコーを設定とみなして書き戻すと、レンジや LED の明るさが壊れるためです。

CORE でレンジ・LED の明るさを書くときは、JS SDK と同じく取付位置に 0xFF（FW 側の値を変えない）を送ります。`compat` の `Orphe` は ORPHE-CORE.py と同じく、読み直した取付位置をそのまま書きます。

`device.available_modes` は、`read_firmware_info()` で読んだ FW で使える取得モード（`STREAMING_4` / `STEP_ANALYSIS` / `FIFO` など）を返します。FW を読んでいなければ絞りません。

INSOLE の streaming mode は 1 = quat・gyro・acc（200Hz）、3 = gyro・acc・圧力（200Hz）、4 = quat・gyro・acc・圧力（100Hz）です。

### FIFO（ロスレス収録）

```python
from orphe_core_insole import FifoRecorder

fifo = FifoRecorder(device)                     # connect() 済みの OrpheCoreInsole
fifo.on('samples', lambda samples: ...)         # 回収したサンプル（FifoSample のリスト、古い順）
fifo.on('data_loss', lambda info: print(info))  # 回復できない欠損が確定したとき
if await fifo.start():                          # 未対応の FW などでは False（error イベントで理由）
    await asyncio.sleep(60)
    await fifo.stop()                           # 取りこぼしを回収してからリアルタイム通信に戻す
    fifo.save_csv('capture.csv')
    print(fifo.collected_count, fifo.dropped_count)  # dropped_count が 0 なら欠損なし
```

| FW | データパケット |
|---|---|
| CORE 20260125 以降 | ヘッダ 0x36・104 バイト・8 サンプル。20260905 より前の FW は蓄積数を返さないので、シリアル番号が進むのを見て現在のシリアルから要求を始める |
| INSOLE 20260510 以降 | ヘッダ 0x36・104 バイト・4 サンプル |
| INSOLE 20260924.1 以降 | ヘッダ 0x3A・200 バイト・8 サンプル（追従の遅れの上限は 750 パケット） |

- `fifo.frames_per_packet` / `fifo.ring_capacity` で受け取っている形式がわかります。`progress` イベントにも入ります。
- `fifo.notify_stats` は届いた notify の内訳です（`{'3a:200': 950, ...}`）。0 件で終わったときの切り分けに使います。
- 形式に合わないデータパケットが届くと、収録ごとに 1 回 `error` イベントで知らせます。
- `checkpoint = fifo.create_checkpoint()` で区間の起点を記録し、`fifo.summarize_since(checkpoint)` でその区間の欠損数をシリアル番号の範囲で数え直せます。

### 歩行解析（INSOLE）

```python
from orphe_core_insole import InsoleGait

gait = InsoleGait(device)                        # connect() 済みの OrpheCoreInsole（INSOLE）
gait.on('gait', lambda row: print(row))          # 1 歩ぶんがそろったとき（GaitRow）
gait.on('step_loss', lambda info: print(info))   # 歩の欠けが決まったとき
if await gait.start():
    await asyncio.sleep(60)
    await gait.stop()
    gait.save_csv('gait.csv')
```

STEP_ANALYSIS の送り方は INSOLE の FW によって違います。どちらのパケットも自動で見分けてデコードし、同じ `GaitRow` で `gait` イベントに渡します。

| FW | 送り方 |
|---|---|
| 20260924 より前 | 1 歩ぶんを 3 種類のサブパケット（ヘッダ 51、20 バイト）に分けて送る。motion（`motion` イベント）も常に届く |
| 20260924 以降 | Step を検出したときに 1 歩ぶんを 1 つのパケット（ヘッダ 59、51 バイト）で送る。motion は無く、静止中は通知が来ない。歩行タイプ `other` が届くことがある |

`gait.sends_only_on_steps` が `True`（INSOLE かつ FW 20260924 以降）のときは、静止中に通知が来なくても故障ではありません。FW 情報は `start()` で読みます（まだ読んでいなければ）。

### 時刻合わせ

```python
device = OrpheCoreInsole(time_sync_samples=5)   # 往復時間を測る回数（0 で合わせない）
await device.connect()
print(device.time_sync)                         # SyncTimeResult（往復時間と書き込んだ時刻）
await device.sync_device_time()                 # あとから合わせ直す
print((await device.read_date_time()).date)     # デバイスの時刻
```

### 圧力の換算（INSOLE）

```python
calibrations = await device.read_pressure_calibrations()  # 非対応 FW・1ch も応答が無いときは None
device.on('converted_pressure', lambda pressure: print(pressure.values))  # [N]
await device.start_sensor_values_notification()
```

- FW 20260428 以降は、個体ごとの校正係数（6ch）を読めます。
- 係数が無い ch は、JS SDK v0.4.0 と同じ既定式で換算します。ADC 生値 x に対して `2.77942·exp(0.00235·x) + 4.14411` で、x が 240 以下なら 0 です。
- 係数での換算結果が NaN・無限大になったときも既定式を使います。
- FIFO の CSV も同じ換算です。
- `read_pressure_calibrations()` は INSOLE 以外で呼んだとき以外は例外を出しません。同時に呼ぶと 1 回の読み取りを共有します。

`compute_cop(values, layout)` で圧力中心を、`validate_pressure(values)` で欠け・負・飽和を調べられます（JS SDK の `computeCoP` / `validatePress` と同じ判定）。

### 圧力センサーの配置（INSOLE）

ハードウェア版によって、ch4・ch5 の位置が違います。`pressure.values[0..5]` は、どちらの版でも ch1〜6 の順に並びます。

| ch | INSL1.0（旧配置） | INSL1.1（新配置） |
|---|---|---|
| 1 | つま先内側 `toeInside` | つま先内側 `toeInside` |
| 2 | 母趾球 `midInside` | 母趾球 `midInside` |
| 3 | つま先外側 `toeOutside` | つま先外側 `toeOutside` |
| 4 | 中足部中央 `center` | 小趾球 `midOutside` |
| 5 | 中足部外側 `midOutside` | 土踏まず外側 `archOutside` |
| 6 | 踵 `heel` | 踵 `heel` |

版は FW 名から判定します。ルールは JS SDK と同じです。
- `INSL-1-0001` 以降（major 1・minor 1 以上）の FW は INSL1.1 です。
- 例外として、`O-L4R5-35xx-BC-INSL-1-0000-20260622-01` も INSL1.1 です。
- それ以外の FW と、FW が読めない古い個体は INSL1.0 です。

`connect()` は FW を読みません。配置を使う前に `read_firmware_info()` を呼んでください。

```python
await device.read_firmware_info()
print(device.hardware_revision)              # 'INSL1.0' / 'INSL1.1'（読む前と CORE では None）
print([label.ja for label in device.pressure_sensor_labels])
layout = device.sensor_layout                # 足ローカル座標（右足基準）。左足は mirror_for_side(layout, 'left')
```

FW を介さずに使う場合は、`insole_hardware_revision(firmware)`、`sensor_layout_for(revision)`、`pressure_sensor_labels_for(revision)` を呼びます。定数 `SENSOR_LAYOUT_INSL1_0` / `SENSOR_LAYOUT_INSL1_1` を直接使うこともできます。
- `SENSOR_LAYOUT` の既定は INSL1.0 です（FW 不明のときの判定と同じ）。
- インソール画像上のマーカー座標は `sensor_layout_image_for(revision)` です（左足の写真基準で x=1 が内側）。
- 座標は、x が内外方向（+ が ch1 側）、y が前後方向（+ がつま先、足長の中央が 0）で、足長を約 1 とする無次元の値です。

### スキャン

```python
for result in await OrpheCoreInsole().scan():   # all_devices=True で ORPHE 以外も
    print(result.name, result.address, result.rssi, result.kind)
    if result.advertisement:                    # INSOLE はアドバタイズにバッテリー・取付位置・FW 版を載せている
        print(result.advertisement.battery, result.advertisement.version)
```

接続したときのアドバタイズは `device.advertisement` に入ります。

### クォータニオン

`quat_to_euler(quat)` で Euler 角（roll / pitch / yaw [rad]）に、`normalize_quaternion_core_style()` / `normalize_quaternion_insole_style()` で正規化できます。式と演算の順序は JS SDK と同じです。

## サンプル

`examples/` にあります。CORE / INSOLE どちらでも動くものは自動判別します。

| ファイル | 内容 |
|---|---|
| `scan.py` | 周りの BLE デバイスと種別を表示 |
| `device_information.py` | device information を表示・設定 |
| `get_sensor_values.py` | センサー値を表示 |
| `get_step_analysis.py` | 歩行解析を表示（CORE） |
| `get_insole_gait.py` | 歩行解析を 1 歩ずつ表示して CSV に保存（INSOLE） |
| `blink_led.py` | LED を点滅（CORE） |
| `multi_devices.py` | 2 台同時接続 |
| `osc.py` | 加速度を OSC で送信（`python-osc`） |
| `plot_sensor_values.py` | 加速度・圧力をリアルタイム描画（`matplotlib`）。`pressure` 引数で圧力 |
| `fifo_record.py` | FIFO で収録して CSV に保存 |
| `gui.py` | tkinter で 2 台の接続・切断 |

```bash
python examples/get_sensor_values.py
```
