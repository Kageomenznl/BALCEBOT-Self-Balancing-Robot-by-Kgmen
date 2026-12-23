/*
 * BALCEBOT_V3 - Self-Balancing PID + WiFi PID API + Auto-Save NVS
 * ESP32 38-pin + MPU6050 (Complementary Filter) + TB6612FNG (STBY -> 3.3V/HIGH)
 * Pin: SDA=21, SCL=22, Motor A (26,27,25), Motor B (32,33,14)
 *
 * PID can be tuned locally at http://balcebot.local or through the Vercel/Neon API.
 * Serial Monitor (115200, set Line ending ke "Newline" atau "Both NL & CR"):
 *   Input langsung (auto-save):
 *     P = 18.5     -> set kp = 18.5
 *     I = 2.0      -> set ki = 2.0 (reset integral_err)
 *     D = 1.35     -> set kd = 1.35
 *     TGT = -1.0   -> set TARGET_DEG = -1.0 (boleh juga T = -1.0)
 *
 *   Tombol cepat:
 *     + / - : geser TARGET_DEG +-0.5 deg (auto-save)
 *     0     : reset TARGET_DEG ke 0.0 deg (auto-save)
 *     r     : reset filter sudut & integral
 *     s     : simpan paksa + cetak offset + target + PID + info WiFi
 *     w     : cek ulang / reconnect WiFi
 *     x     : hapus simpanan NVS & balik ke nilai default

# BALCEBOT V3 — Wi-Fi PID Tuner

Dashboard untuk mengatur parameter PID robot self-balancing. Bisa berjalan lokal melalui Flask atau dari situs publik melalui API Vercel dan database Neon. Aplikasi ini tidak memakai Serial Monitor untuk mengirim nilai PID dan tidak menampilkan telemetri.

Versi aktif proyek ada di root repositori. Folder `files (1)/balcebot-project` adalah snapshot lama dan dipertahankan tanpa perubahan.

## Fitur

- Mengatur `Kp`, `Ki`, `Kd`, target sudut (`TGT`), dan toleransi sudut dari browser.
- Menghubungkan dashboard ke ESP32 melalui Wi-Fi.
- Mode lokal melalui Flask atau mode cloud melalui API Vercel dan Neon.
- Memuat nilai PID yang sedang dipakai ESP32 saat terhubung.
- Menyimpan perubahan PID ke NVS secara otomatis oleh firmware.
- Validasi rentang nilai sebelum dikirim.
- Panduan tuning berdasarkan gejala, tanpa autotuning motor otomatis.

## Kebutuhan

- ESP32 dengan firmware pada `BALCEBOT_V3.ino`.
- Komputer dan ESP32 terhubung ke jaringan Wi-Fi yang sama.
- Python 3.10 atau lebih baru.
- Browser modern.
- Library standar ESP32 **HTTPClient** dan **WiFiClientSecure** untuk mode cloud.

## 1. Siapkan konfigurasi firmware

1. Salin `wifi_secrets.example.h` menjadi `wifi_secrets.h` di folder yang sama dengan sketch.
2. Isi `WIFI_SSID` dan `WIFI_PASSWORD` dengan Wi-Fi 2.4 GHz yang digunakan ESP32.
3. Jangan masukkan `wifi_secrets.h` ke GitHub. File tersebut sudah diabaikan oleh `.gitignore`.
4. Untuk mode cloud, isi `NEON_API_HOST` dengan domain Vercel dan `NEON_API_TOKEN` dengan token akses 64 karakter hex yang sama dengan `CONTROL_TOKEN` di Vercel.
5. Pilih board dan port ESP32, lalu upload firmware.

Firmware tetap menyediakan API lokal di `balcebot.local`. Mode cloud mengirim polling HTTPS keluar ke API Vercel; tidak perlu membuka port masuk pada router. Perintah PID diambil tiap 2 detik, diterapkan melalui antrean firmware, lalu disimpan otomatis ke NVS.

> API HTTP lokal ESP32 tidak memakai autentikasi; gunakan hanya pada jaringan yang dipercaya. Mode cloud memakai token akses bersama yang harus dirahasiakan. Token hanya disimpan sementara di memori halaman web.

## 2. Jalankan dashboard

Buka PowerShell atau terminal di folder proyek, lalu jalankan:

```powershell
python -m pip install -r requirements.txt
python app.py
```

Server hanya menerima koneksi lokal pada komputer tersebut. Mode lokal tersedia melalui Flask; mode Neon hanya tersedia saat membuka situs Vercel yang sudah dideploy. Buka alamat berikut di browser komputer yang sama:

```text
http://127.0.0.1:5000
```

## 3. Hubungkan secara lokal dan atur PID

1. Nyalakan hotspot HP, lalu sambungkan **ESP32 dan komputer** ke hotspot yang sama. Komputer menjalankan dashboard, jadi jangan hanya menyambungkan ESP32 ke hotspot.
2. Pilih **Lokal · Flask di komputer ini** dan masukkan `balcebot.local` pada kolom **Alamat robot**. Jika gagal, lihat daftar perangkat/klien yang tersambung di pengaturan hotspot HP dan masukkan IP ESP32.
3. Pilih **Hubungkan**. Nilai PID dari firmware akan dimuat ke form.
4. Ubah nilai lalu pilih **Kirim parameter**.
5. Firmware menerapkan nilai baru dan menyimpannya otomatis setelah sekitar 1,5 detik tanpa perubahan berikutnya.

## 4. Mode cloud dengan Neon

Web Vercel menyimpan perintah melalui API server-side ke Neon. ESP32 melakukan polling HTTPS ke API yang sama setiap 2 detik, mengambil PID baru, lalu firmware menerapkannya dan menyimpan ke NVS. Laptop/browser dan ESP32 boleh memakai jaringan berbeda; keduanya hanya perlu akses internet. Polling memberi respons hampir langsung, bukan push instan.

1. Pilih project Neon yang dipakai MANOV (atau buat project jika belum ada), lalu salin connection string database. Jangan masukkan connection string ke HTML atau firmware.
2. Buat token acak 64 karakter hex:

   ```powershell
   python -c "import secrets; print(secrets.token_hex(32))"
   ```

   Simpan token secara privat. Masukkan sebagai `CONTROL_TOKEN` di **Vercel → Project Settings → Environment Variables**, dan sebagai `NEON_API_TOKEN` di `wifi_secrets.h`. Jangan commit atau kirim token lewat chat.
3. Tambahkan `DATABASE_URL` ke Environment Variables Vercel menggunakan connection string Neon. Terapkan untuk environment Production.
4. Deploy atau redeploy project ke Vercel setelah kedua environment variable tersimpan. Endpoint API akan membuat tabel `balcebot_pid_state` otomatis pada permintaan pertama; tidak perlu membuka akses publik ke database.
5. Isi `NEON_API_HOST` dengan hostname situs Vercel (tanpa `https://`) pada `wifi_secrets.h`, lalu upload ulang firmware.
6. Buka situs Vercel, pilih **Neon · dari internet**, masukkan token yang sama, lalu tekan **Hubungkan**. Setelah badge menunjukkan ESP32 terhubung, ubah parameter dan tekan **Kirim parameter**.

Status dan perintah PID dilindungi token, divalidasi dengan rentang firmware, dan hanya API Vercel yang memiliki connection string Neon. Endpoint menerima akses melalui HTTPS; tidak perlu port masuk atau broker MQTT.

Tes API lokal:

```powershell
npm test
```

Rentang yang diterima:

| Parameter | Rentang |
| --- | ---: |
| Kp | 0–100 |
| Ki | 0–50 |
| Kd | 0–50 |
| Target sudut | −10–10 derajat |
| Toleransi sudut | ±0.10–5.00 derajat (default ±1.20°) |

Firmware menghentikan koreksi motor selama error sudut berada di dalam toleransi tersebut. Mulai dari nilai default dan naikkan sedikit demi sedikit hanya jika noise IMU masih memicu respons motor.

## Tuning terbimbing

Panel **Tuning terbimbing** memberi saran perubahan kecil berdasarkan gejala yang kamu amati, seperti koreksi lemah, osilasi, getaran setelah Kd dinaikkan, pemulihan lambat, atau robot yang terus condong.

1. Hubungkan ke robot dan amati perilakunya di area uji yang aman.
2. Pilih gejala, lalu tekan **Tampilkan panduan**.
3. Jika tersedia, tekan **Isi saran ke form** untuk menyalin perubahan kecil ke parameter.
4. Tinjau nilainya dan tekan **Kirim parameter** hanya jika sudah siap.

Panduan ini tidak membaca telemetri, tidak menggerakkan motor, dan tidak mengirim nilai secara otomatis. Ubah satu parameter setiap percobaan. Autotuning/oscillation test tidak disediakan.

## Troubleshooting

- **ESP32 tidak tersambung ke hotspot:** pastikan hotspot 2.4 GHz aktif dan SSID/password di firmware sama persis dengan yang ditampilkan HP.
- **Dashboard tidak bisa terhubung ke ESP32:** pastikan komputer dan ESP32 sama-sama tersambung ke hotspot HP. Masukkan IP ESP32 dari daftar perangkat hotspot karena `balcebot.local` mungkin tidak didukung.
- **IP ESP32 tidak terlihat atau koneksi antarperangkat gagal:** beberapa hotspot membatasi komunikasi antar-klien. Periksa apakah hotspot memiliki opsi isolasi klien/perangkat; jika ada, matikan. Jika tidak ada, gunakan router Wi-Fi yang mengizinkan perangkat saling berkomunikasi.
- **Alamat IP tidak diketahui:** periksa daftar perangkat/klien tersambung pada pengaturan hotspot HP. Serial Monitor juga dapat dipakai untuk melihat pesan boot/IP, tetapi tidak diperlukan untuk mengatur PID dari dashboard.
- **Port 5000 sedang dipakai:** tutup aplikasi lain yang memakai port tersebut sebelum menjalankan `app.py`.
- **Kunci akses ditolak:** pastikan `CONTROL_TOKEN` Vercel dan `NEON_API_TOKEN` di firmware sama persis, lalu redeploy Vercel dan upload ulang firmware.
- **ESP32 belum online:** pastikan `DATABASE_URL` terpasang di Vercel, `NEON_API_HOST` sesuai domain Vercel, firmware terbaru sudah di-upload, dan ESP32 mendapat akses internet. Periksa Serial Monitor untuk pesan `[NEON]`.
- **API database gagal:** periksa status deployment Vercel dan connection string `DATABASE_URL`; jangan mengirim connection string lewat chat.
- **Parameter tidak dapat dikirim:** pastikan badge ESP32 online dan nilai berada dalam rentang yang tertera. Firmware mengonfirmasi perintah setelah masuk antrean PID; NVS menyimpan perubahan otomatis sekitar 1,5 detik kemudian.

## Keselamatan

Saat tuning, gunakan area uji lapang dan penahan/rig yang tidak mengganggu gerak roda. Sediakan sakelar daya fisik untuk menghentikan motor jika robot bergerak tak terkendali. Lakukan tuning hanya di jaringan pribadi yang dipercaya.
