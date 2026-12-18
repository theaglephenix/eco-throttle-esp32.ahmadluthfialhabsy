# ECO-THROTTLE: Monitor Throttle dan Proteksi Over Current

Proyek simulasi unit informasi pengemudi untuk kendaraan listrik hemat energi menggunakan **ESP32 DevKit**, **Potensiometer** (throttle), **OLED SSD1306 128x64 (I2C)**, dan **Buzzer** di simulator **Wokwi**.

> **Tautan Proyek Wokwi:** https://wokwi.com/projects/483730966586898433  
> **Video Demo:** https://drive.google.com/file/d/1NpD0YWc9IUnrWPx3ouaDYib47YJMyBj7/view?usp=sharing

---

## 1. Daftar Komponen & Pemetaan Pin

| Komponen | Pin Komponen | Pin ESP32 | Fungsi |
| :--- | :--- | :--- | :--- |
| **Potensiometer** | `VCC` | `3V3` | Catu daya referensi 3.3V |
| | `GND` | `GND` | Ground |
| | `SIG` | `GPIO 34` (ADC1) | Membaca posisi bukaan throttle (12-bit: 0–4095) |
| **OLED SSD1306 (128x64 I2C)** | `VCC` | `3V3` | Catu daya OLED |
| | `GND` | `GND` | Ground |
| | `SDA` | `GPIO 21` | Jalur data I2C |
| | `SCL` | `GPIO 22` | Jalur clock I2C |
| **Buzzer** | `Pin 1` (+) | `GPIO 23` | Sinyal PWM / nada alarm (`tone()`) |
| | `Pin 2` (-) | `GND` | Ground |

---

## 2. Cara Kerja Sistem

1. **Pembacaan Throttle & Filter Stabil:**
   - Potensiometer dibaca dengan ADC 12-bit (`0–4095`) tiap `20 ms`.
   - Nilai ADC disaring menggunakan *moving average* (`8` sampel) agar pembacaan stabil dan tidak berkedip-kedip.
   - Diberi *deadzone* bawah (`<= 120`) dan atas (`>= 3975`) sehingga posisi `0%` dan `100%` mudah dicapai dengan tepat.
2. **Simulasi Arus Baterai dengan Efek Lag:**
   - Arus puncak ditetapkan sebesar `30.0 A` pada bukaan throttle `100%`.
   - Arus simulasi bergerak bertahap menuju arus target menggunakan filter inersia orde-1 tiap `50 ms`, sehingga saat throttle diputar mendadak, arus naik/turun secara halus meniru inersia motor.
   - Saat throttle dilepas (`0%`), arus turun bertahap hingga `0.0 A`.
3. **Proteksi Over Current dengan Histeresis:**
   - Alarm **aktif** ketika arus melebihi **`25.0 A`** (`> 25 A`, sekitar `83%` throttle).
   - Alarm tetap aktif selama arus belum turun di bawah **`22.0 A`** (mencegah alarm menyala-mati berulang di sekitar ambang `25 A`).
   - Alarm **mati** kembali ketika arus turun di bawah **`22.0 A`** (`< 22 A`).
4. **Antarmuka OLED & Alarm Buzzer:**
   - OLED menampilkan status (`NORMAL` atau banner berkedip `! OVER CURRENT !`), persentase throttle ukuran besar, arus baterai (`1` angka di belakang koma), bar visual throttle dengan penanda batas `25 A`, serta grafik riwayat arus `I(t)`.
   - Buzzer berbunyi putus-putus (`200 ms` nyala / `200 ms` mati pada frekuensi `2000 Hz`) hanya saat *over current*.
5. **Penjadwalan Non-Blocking & Bonus Telemetry:**
   - Seluruh siklus berjalan menggunakan `millis()` tanpa `delay()` di dalam `loop()`.
   - Serial Monitor (`115200 baud`) menerima data telemetry dalam format CSV (`waktu_ms,throttle_persen,arus_A,status`).

---

## 3. Cara Menjalankan di Wokwi

1. Buka [https://wokwi.com/](https://wokwi.com/) dan buat proyek baru dengan template **ESP32**.
2. Salin isi [`sketch.ino`](./sketch.ino) ke tab `sketch.ino`.
3. Salin isi [`diagram.json`](./diagram.json) ke tab `diagram.json`.
4. Tambahkan file `libraries.txt` berisi:
   ```text
   Adafruit GFX Library
   Adafruit SSD1306
   ```
5. Klik **Start the simulation** dan putar potensiometer untuk menguji seluruh skenario.

---

## 4. Hasil Pengujian (Skenario Uji 1–6)

| No | Skenario | Hasil yang Diharapkan | Status |
| :-: | :--- | :--- | :-: |
| 1 | Throttle diputar ke `0%` | OLED menampilkan `0%`, arus `0.0 A`, buzzer diam | [ done ] |
| 2 | Throttle dinaikkan perlahan sampai `50%` | Persentase & arus (`~15.0 A`) naik halus, tanpa alarm | [done] |
| 3 | Throttle dinaikkan sampai sekitar `90%` | Banner `! OVER CURRENT !` berkedip & buzzer berbunyi putus-putus | [done] |
| 4 | Throttle diturunkan sedikit hingga arus `~23 A` | Alarm masih aktif (belum di bawah `22 A`) | [done] |
| 5 | Throttle diturunkan hingga arus di bawah `22 A` | Alarm mati dan buzzer diam | [done] |
| 6 | Throttle diputar cepat `0%` -> `100%` | Arus naik bertahap menuju `30.0 A`, tidak langsung loncat | [done] |

---

## 5. Tangkapan Layar Rangkaian & OLED

> *Lampirkan tangkapan layar Anda dari simulasi Wokwi di folder `docs/` atau langsung unggah ke GitHub:*
> - **Rangkaian Keseluruhan & Kondisi Normal:** <img width="725" height="838" alt="{321A26E6-2996-436D-BB33-E1473C29DF58}" src="https://github.com/user-attachments/assets/40895dfb-b99b-4228-8ac8-2b541f021002" />`
> - **Kondisi Over Current (OLED & Buzzer Aktif):** <img width="872" height="827" alt="{AEB8FE42-5119-4ED6-BE4D-917210BF1F36}" src="https://github.com/user-attachments/assets/db101001-4978-40e2-9ce7-16497b320f33" />`
> - **Screenshot Prompting AI:**
> - <img width="580" height="784" alt="{68B21945-C1BD-4782-8CF3-17409FDD0204}" src="https://github.com/user-attachments/assets/02c2b2da-cfff-4314-a781-f590bad81c68" />` <img width="582" height="569" alt="{D5E77233-5E47-4707-955A-6FB23CBE58F0}" src="https://github.com/user-attachments/assets/d33df025-2249-42d3-a665-afc74be74033" /> <img width="566" height="598" alt="{E9E11204-CC9D-4641-8C3A-2FDC56E5EB02}" src="https://github.com/user-attachments/assets/30b24ab0-2bf5-4bb3-b250-741dfdffe2f0" />

 

---

## 6. Kendala yang Ditemui & Solusi

- **Fluktuasi pembacaan ADC & kesulitan mencapai tepat 0% / 100%:**  
  Diselesaikan dengan filter *moving average* 8 sampel dan penerapan *deadzone* di batas bawah (`120`) serta batas atas (`3975`).
- **Arus sulit bernilai tepat `0.0 A` saat peluruhan eksponensial mendekati nol:**  
  Ditambahkan ambang *zero-snap* (`0.05 A`) ketika throttle berada di posisi `0%` agar tampilan arus bersih di `0.0 A`.
- **Kompatibilitas API PWM ESP32 di Wokwi (Core v2 vs Core v3):**  
  Menggunakan fungsi standar `tone()` / `noTone()` yang didukung penuh pada Arduino-ESP32 versi terbaru tanpa konflik fungsi `ledcSetup()` lama, serta menjaga agar pemanggilan hanya terjadi saat status berubah.
