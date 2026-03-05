# Dynamic Tank Level Control Simulator

![Python](https://img.shields.io/badge/Python-3.10%2B-3776AB?logo=python&logoColor=white)
![Status](https://img.shields.io/badge/Status-Active-22C55E)
![Platform](https://img.shields.io/badge/Platform-Windows-0078D6?logo=windows&logoColor=white)
![GUI](https://img.shields.io/badge/GUI-Tkinter%20%2B%20Matplotlib-0EA5A5)
![Repo](https://img.shields.io/badge/Repo-Public-2563EB)

English version is available in `README.en.md`.

Simulator kontrol level tangki berbasis `Python + Tkinter + Matplotlib` dengan visualisasi real-time, model PID, dan disturbance yang bisa dikonfigurasi.

Project ini disusun per revisi file (`Rev00` sampai `Rev05`) agar progres pengembangan mudah dilacak.

## Tujuan Project

- Mensimulasikan dinamika level tangki dengan persamaan:
  - `A * dh/dt = Fin - Fout - Dist`
  - `Fout = Cd * sqrt(h)`
- Menguji beberapa varian kontrol PID.
- Melihat respon sistem terhadap gangguan (`disturbance`) secara real-time.
- Menyediakan ekspor data hasil simulasi untuk analisis lanjutan.

## Struktur File

- `tank_pid_single_window_Rev00.py`: baseline single-window simulator.
- `tank_pid_single_window_Rev01.py`: peningkatan layout agar lebih responsif.
- `tank_pid_single_window_Rev02.py`: versi v3.0 dengan panel dan visualisasi lebih lengkap.
- `tank_pid_single_window_Rev02a.py`: v3.2 dengan disturbance lanjutan, metrik PID, export CSV/PNG.
- `tank_pid_single_window_Rev03.py`: branch pengembangan v3.1 (export CSV + disturbance mode step/sine).
- `tank_pid_single_window_Rev04.py`: branch pengembangan v3.2 (export PNG + metrik PID + pulse disturbance).
- `tank_pid_single_window_Rev05.py`: v3.3 (baseline aktif pengembangan dengan preset PID, settling band, export JSON).

## Fitur Utama Saat Ini (Disarankan Jalankan `Rev05`)

- GUI single-window dengan panel kiri (control) dan panel kanan (visualisasi).
- Grafik real-time:
  - `Level h(t)`
  - `Error e(t)`
  - `Fin dan Fout`
  - `Disturbance`
- Model PID:
  - `Standard`
  - `PI-D`
  - `I-PD`
  - `PID + Filter`
- Disturbance:
  - Aktivasi ON/OFF
  - Mode `step`, `sine`, `pulse`
  - Parameter amplitudo, frekuensi, periode, duty cycle
- Metrik performa PID real-time:
  - Rise Time
  - Overshoot
  - Settling Time
- Settling band 2% pada grafik level (`SP +/- 2%`) untuk inspeksi visual kestabilan.
- Preset tuning PID:
  - `Conservative`
  - `Balanced`
  - `Aggressive`
- Export:
  - `CSV` untuk histori sinyal
  - `PNG` untuk snapshot visualisasi
  - `JSON` untuk snapshot parameter + metrik + histori

## Changelog Per Revisi

### Rev00

Fokus:

- Implementasi awal simulator PID tangki dalam 1 jendela.
- Integrasi Tkinter + Matplotlib embedding.
- Kontrol parameter dasar PID dan plant.

Detail fitur:

- Simulasi dasar `Fin` (PID) dan `Fout` (gravitasi).
- Disturbance dasar on/off berbasis amplitudo konstan.
- Visualisasi level tangki dan kurva waktu.

### Rev01

Fokus:

- Penyempurnaan struktur layout agar lebih resizable.

Detail fitur:

- Root window mulai memakai konfigurasi grid yang lebih konsisten.
- Panel kiri/kanan lebih stabil saat resize.
- Perbaikan ergonomi visual control panel.

### Rev02 (v3.0)

Fokus:

- Upgrade visual dan pemisahan panel secara lebih matang.

Detail fitur:

- Layout explorer-style dengan `PanedWindow`.
- 4 grafik utama: level, error, aliran (`Fin+Fout`), disturbance.
- Status bar ringkas untuk nilai penting.
- Tangki animasi lebih kaya (gauge, wave, indikator).

### Rev02a (v3.2)

Fokus:

- Menjadikan branch utama kerja dengan fitur analisis dan ekspor.

Detail fitur tambahan:

- Disturbance mode lengkap:

  - `step`: gangguan konstan.
  - `sine`: gangguan sinusoidal.
  - `pulse`: gangguan pulsa periodik.

- Parameter disturbance diperluas:

  - `dist_amp`, `dist_freq`, `dist_period`, `dist_duty`.

- Tombol export:

  - `EXPORT CSV`: simpan histori `t, h, SP, Fin, Fout, error, disturbance`.
  - `EXPORT PNG`: simpan snapshot visualisasi.

- Metrik performa kontrol ditampilkan real-time:

  - Rise Time (mencapai 90% setpoint)
  - Overshoot (%)
  - Settling Time (band 2%)

- Tracking perubahan setpoint (`sp_change_t`) agar metrik dihitung dari momen perubahan target.

### Rev03 (branch v3.1)

Fokus:

- Eksperimen penambahan export CSV dan mode disturbance awal.

Detail fitur:

- Tambah mode disturbance `Step` dan `Sine`.
- Tambah tombol `EXPORT CSV`.
- Update status disturbance menampilkan mode aktif.

### Rev04 (branch v3.2)

Fokus:

- Kelanjutan branch Rev03 dengan fitur analisis lanjut.

Detail fitur:

- Tambah disturbance mode `Pulse` dengan period dan duty.
- Tambah tombol `EXPORT PNG`.
- Tambah metrik PID otomatis (Rise Time, Overshoot, Settling Time).

### Rev05

Fokus:

- Menjadi baseline aktif untuk eksperimen tuning dan reporting.

Detail fitur (v3.3):

- Tambah preset tuning PID agar switching gain lebih cepat:

  - `Conservative`: respon halus dengan overshoot rendah.
  - `Balanced`: kompromi kecepatan dan kestabilan.
  - `Aggressive`: respon cepat dengan risiko overshoot lebih tinggi.

- Tambah visualisasi settling band 2% pada grafik level:

  - Dua garis bantu `SP +2%` dan `SP -2%`.
  - Area band diarsir tipis agar status masuk-keluar band mudah dibaca.

- Tambah `EXPORT JSON` untuk laporan simulasi:

  - Metadata export time dan versi simulator.
  - Parameter model PID dan plant.
  - Konfigurasi disturbance aktif.
  - Ringkasan metrik kontrol (`Rise Time`, `Overshoot`, `Settling Time`).
  - Histori lengkap sinyal simulasi.

- `Rev05` tetap kompatibel dengan flow export sebelumnya:

  - `EXPORT CSV` untuk data tabel cepat.
  - `EXPORT PNG` untuk dokumentasi visual grafik.

## Instalasi dan Menjalankan

## Prasyarat

- Python 3.10+ (disarankan 3.12)
- Paket pada `requirements.txt`

## Setup environment (PowerShell)

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
```

## Jalankan simulator

```powershell
python .\tank_pid_single_window_Rev02a.py
```

Untuk baseline aktif pengembangan:

```powershell
python .\tank_pid_single_window_Rev05.py
```

## Step-by-Step Menjalankan Program (Windows + PowerShell)

1. Buka folder project ini di VS Code.
1. Buka terminal PowerShell di folder project.
1. Cek Python tersedia:

```powershell
python --version
```

1. Buat virtual environment (sekali saja, jika belum ada):

```powershell
python -m venv .venv
```

1. Aktifkan virtual environment:

```powershell
.\.venv\Scripts\Activate.ps1
```

1. Install dependency:

```powershell
pip install -r requirements.txt
```

1. Jalankan program utama (`Rev05`):

```powershell
python .\tank_pid_single_window_Rev05.py
```

1. Di GUI, klik `START` untuk mulai simulasi.
1. (Opsional) Gunakan tombol `EXPORT CSV`, `EXPORT PNG`, atau `EXPORT JSON`.
1. Untuk berhenti, tutup jendela GUI atau kembali ke terminal lalu tekan `Ctrl + C`.

Catatan jika Anda sudah punya venv lain (misal `.venv3128`):

- Aktifkan venv tersebut, tidak perlu membuat `.venv` baru.
- Contoh activate:

```powershell
& ".\.venv3128\Scripts\Activate.ps1"
```

## Troubleshooting Cepat

1. Error: `running scripts is disabled on this system`

- Penyebab: kebijakan eksekusi PowerShell membatasi script `.ps1`.
- Solusi (untuk user saat ini saja):

```powershell
Set-ExecutionPolicy -Scope CurrentUser RemoteSigned
```

1. Error: `No module named numpy` atau `No module named matplotlib`

- Penyebab: dependency belum terpasang di environment yang aktif.
- Solusi:

```powershell
pip install -r requirements.txt
```

1. Program tidak jalan karena Python command berbeda

- Solusi: jalankan Python langsung dari environment yang benar:

```powershell
& ".\.venv3128\Scripts\python.exe" .\tank_pid_single_window_Rev05.py
```

1. Jendela GUI tidak muncul atau langsung tertutup

- Pastikan perintah dijalankan di terminal interaktif lokal (bukan mode headless).
- Jalankan ulang dari terminal PowerShell biasa dan cek pesan error jika ada.
- Jika perlu, update paket grafik:

```powershell
pip install --upgrade matplotlib
```

1. Tombol export gagal menyimpan file

- Pastikan folder tujuan memiliki izin tulis.
- Hindari nama file dengan karakter spesial yang tidak valid.
- Coba simpan ke folder sederhana seperti `Documents`.

## Export Data

- Klik `EXPORT CSV` untuk menyimpan histori simulasi.
- Klik `EXPORT PNG` untuk menyimpan snapshot figure.
- Klik `EXPORT JSON` untuk menyimpan laporan parameter + metrik + histori.
- File export sengaja masuk `.gitignore` (`*.csv`, `*.png`, `*.json`) agar repo tetap bersih.

## Persiapan Sync ke GitHub

Project sudah disiapkan dengan:

- `.gitignore` (venv, cache Python, file export, file editor).
- `requirements.txt` untuk dependency.
- `README.md` lengkap dengan changelog per revisi.

Jika belum init Git, jalankan:

```powershell
git init
git add .
git commit -m "Initialize tank PID simulator with revisioned history and docs"
```

Contoh connect ke remote GitHub:

```powershell
git branch -M main
git remote add origin https://github.com/<username>/<repo>.git
git push -u origin main
```

## Rekomendasi Workflow Lanjutan

- Gunakan `Rev05` sebagai file aktif untuk fitur baru.

- Setiap fitur baru:

  - Tambahkan ringkasan fitur di header file versi terkait.
  - Update bagian `Changelog Per Revisi` pada `README.md`.

- Simpan perubahan per fitur dalam commit terpisah agar histori Git rapi.
