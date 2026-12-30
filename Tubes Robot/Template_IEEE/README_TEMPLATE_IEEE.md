# Template Resmi IEEE Conference (A4)

Folder ini menyimpan acuan resmi **IEEEtran** yang diunduh langsung dari CTAN (`https://mirrors.ctan.org/macros/latex/contrib/IEEEtran/`):

- `IEEEtran.cls` — kelas resmi IEEEtran untuk publikasi konferensi/jurnal IEEE (281.957 byte).
- `conference_101719.tex` — berkas contoh resmi `bare_conf.tex` untuk makalah konferensi IEEE (20.926 byte).

> **Catatan unduhan `.docx` langsung dari `ieee.org`:** Tautan resmi `conference-template-a4.docx` di situs `ieee.org` mengembalikan respons `HTTP 202` (tantangan anti-bot) saat diunduh otomatis melalui skrip. Karena itu, spesifikasi layout resmi A4 diadopsi langsung ke berkas `Tubes Robot/Laporan_Akhir_Paper_Tubes.docx` / `.pdf`:
>
> - **Ukuran kertas:** A4 (`210 mm × 297 mm`).
> - **Margin:** Atas `19 mm`, Bawah `25 mm` (tanpa blok *copyright* IEEE), Kiri/Kanan `14,32 mm`.
> - **Kolom:** 2 kolom selebar `88,57 mm`, jarak antar-kolom (*gutter*) `4,22 mm`.
> - **Font:** Times New Roman seluruh dokumen, tanpa garis *header* di halaman isi.
> - **Judul & Penulis:** Rata tengah, blok penulis tersusun simetris 2 baris (3 + 2 penulis).
> - **Abstrak & Kata Kunci:** Berada di kolom kiri halaman pertama, diawali *`Abstrak—`* dan *`Kata Kunci—`* (9 pt bold).
> - **Heading Level 1:** Rata tengah, angka Romawi, huruf kapital (`I. PENDAHULUAN`, dst.; `REFERENSI` tanpa angka).
> - **Heading Level 2:** Rata kiri, huruf miring (`A. ...`, `B. ...`).
> - **Paragraf Isi:** 9,5 pt justified dengan indentasi baris pertama `4,3 mm` (`0,17"`).
> - **Tabel (`TABEL I–VI`):** Keterangan rata tengah di atas tabel (angka Romawi + judul kapital), tanpa garis vertikal (gaya *horizontal-only* IEEE).
> - **Gambar (`Gambar 1–10`):** Keterangan di bawah gambar (8 pt).
> - **Persamaan:** Rata tengah dengan nomor `(1)`, `(2)`, dst. rata kanan menggunakan *tab stop*.
> - **Daftar Pustaka:** 8 pt *hanging indent* `[1] ...`.

Jika suatu saat ingin mengunduh berkas `.docx` asli secara manual lewat peramban, buka:
https://www.ieee.org/conferences/publishing/templates.html
