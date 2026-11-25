# 05b tanı: t05b basamak yanıtlarındaki sabit çarpanın kaynağı

- **Veri:** yalnızca `logs/noc/t05b_ref_shaping/` altındaki mevcut loglar (npz, events, meta; uavpos,
  uavatt, rotorcraft, opti ve pom logları). **Yeni uçuş yapılmadı.**
- **Betik:** `noc/analysis/a05b_diagnosis.py`.
- **Çıktılar:** `noc/results/05b_diagnosis/metrics.json` ve `steps_rtf.png`.
- **Tekrar üretme:** `.venv/bin/python -m noc.analysis.a05b_diagnosis`. Rastgelelik yalnızca §5'te var
  (`seed = 0`). Girdi SHA-256 değerleri `metrics.json` → `inputs` altında.
- **Ölçüt kararı:** t05b ön kayıtlı ölçütlere göre **KALDI** (`05b_ref_shaping.md`). Bu rapor o kararı
  değiştirmez. Ölçüt dosyasına dokunulmadı.
- **Kural:** basamak yanıtlarına bitki parametresi fit edilmedi. Her bölüm zincirin bir halkasının
  istenen denklemi üretip üretmediğini kontrol ediyor.

**Etiketler**

| Etiket | Anlamı |
|---|---|
| **[ÖLÇÜM]** | logda veya portta doğrudan duran değer: konum, rotor hızı, jiroskop, süre, geri okunan kazanç |
| **[HESAP]** | loglardan offline türetilen değer: eğim, R², yüzdelik, ortalama |
| **[KESTİRİM]** | bir model varsayımına dayanan yorum veya öngörü |

Saat tabanı: bütün loglar host/container duvar saatinde (ortak çekirdek saati).

---

## Özet

1. **Kuvvet yasası doğru.** uavpos'un y kuvveti, şekillendirmenin istediği K_y(y_d − y) + K_vy(v_d − v)
   kuvvetiyle eğim c = 0.994 (K_y = 5) ve 0.992 (K_y = 10) ile örtüşüyor, R² ≥ 0.996 [HESAP].
   Beklenen c ≈ 0.45 komut tarafında yok. **Sorun bitki tarafında.**
2. **Kazançlar uygulanmış.** Geri okuma komutla aynı [ÖLÇÜM]. Çalışan servo uçuş boyunca Kpxy = 5,
   Kvxy = 7, Kpz = 25, Kvz = 18 ve Kiz = 0 ile hesap yapıyor; artık 1e-6 N mertebesinde [HESAP].
3. **Bitki: simülasyon duvar saatinden yavaş akıyor.**
   - Optitrack açısının duvar saatine göre türevi, jiroskop hızının **0.690** katı (R² 0.94) [HESAP].
     Değer üç eksende ve uçuş boyunca 0.67–0.72 aralığında.
   - Momentum dengesi m·Δv / ∫F dt = 0.42–0.47 [HESAP]. Bu, 0.690² = 0.477 ile uyumlu.
   - Zaman ölçeği s = 0.69 ise beklenenler: ω_n oranı = s = **0.69**, ζ = 0.5·s = **0.345**
     [KESTİRİM]. Ölçülen: oran 0.677 / 0.661, ζ 0.32–0.37 [HESAP].
4. **Kütle ve diğer bitki parametreleri çarpanı açıklamıyor.**
   - Kütle farkı ω_n'de %0.2 [HESAP].
   - cf ve itki eksenleri SDF ile aynı [HESAP].
   - vfxy/vfz/vtxy/vtz sürtünme değil, titreşim genliği [ÖLÇÜM: doküman].
5. **Döngü.** 48 uzun aralığın hiçbiri geç başlayan döngü değil. t_mono döngü **sonunda** kaydediliyor,
   uzun aralıklar o döngünün iş süresinden geliyor. Gerçek döngü başlangıcında p95 = 21.2 ms ve 30 ms'yi
   aşan aralık yok [HESAP].
6. **x kayması.** 1.75 cm, K_y değişmeyen pencere çiftlerinin dağılımında **80. yüzdelikte** [HESAP].
   Çiftlerin %61'i 1 cm eşiğini aşıyor. Uyarı: bu uçuşta her çift bir y basamağı içeriyor (§5).

---

## 1. Kuvvet yasası çarpanı

**Yöntem.** Hedef kuvvet f* = K_y(y_d − y) + K_vy(0 − v_y). Şekillendirme sırasında v_d = 0 ve a_d = 0.
Eğim, f ≈ c·f* modelinin orijinden geçen en küçük kareler çözümü. Pencereler K_y sabitken:

- K_y = 5: ilk basamaktan 5 → 10 değişimine kadar
- K_y = 10: 5 → 10 değişiminden 10 → 5 değişimine kadar

Yazmadan sonraki ilk 50 ms dışarıda bırakıldı.

| Veri | K_y = 5: c | R² | K_y = 10: c | R² |
|---|---|---|---|---|
| uavpos.log 1 kHz; y, v uavpos'un kendi durumu (y = yd + e_y) | **0.994** | **0.997** | **0.992** | **0.996** |
| npz `uav_input.thrust` kaydedildiği gibi, 50 Hz; y, v şekillendirmenin kullandığı pom değerleri | 0.973 | 0.980 | 0.960 | 0.967 |
| npz `uav_input.thrust`, pom tutumuyla gövdeden dünyaya döndürülmüş, 50 Hz | 1.059 | 0.441 | 0.942 | 0.653 |

Bütün değerler [HESAP]; girdiler [ÖLÇÜM].

**İki terimli kontrol** (uavpos.log, f = a·(y_d − y) + b·(−v)) [HESAP]:

| | a | tasarım K_y | b | tasarım K_vy |
|---|---|---|---|---|
| K_y = 5 | 4.970 | 5 | 3.667 | 3.688 |
| K_y = 10 | 9.915 | 10 | 5.105 | 5.215 |

**`uav_input` zaten dünya çerçevesinde.** İstendiği gibi döndürülmüş hali de tabloda. Döndürünce R²
düşüyor (0.44 / 0.65), çünkü veri iki kez döndürülmüş oluyor. Kanıt, ölçülen rotor hızlarından
`compute_G` ile hesaplanan kuvvete dayanıyor [HESAP]:

| Karşılaştırma | c | R² | Sonuç |
|---|---|---|---|
| rotor kuvveti, optitrack tutumuyla dünyaya çevrilmiş, y ↔ uavpos `fy` | 1.015 | 0.928 | uavpos f **dünya** çerçevesinde |
| rotor kuvveti, gövde y ↔ uavpos `fy` | 0.985 | 0.579 | gövde çerçevesiyle uyumsuz |
| rotor kuvveti, gövde y ↔ uavatt `fy` | 0.999 | 0.986 | uavatt f **gövde** çerçevesinde |

Bu yüzden ana sonuç uavpos.log satırına dayanıyor. Kaydedilmiş `uav_input`'tan çıkan c = 0.96–0.97 de
1'e yakın. Aradaki küçük fark, 50 Hz döngüde pom okuması ile `uav_input` okuması arasındaki birkaç
ms'den geliyor [KESTİRİM].

**uavpos'un kendi yasası** (05a biçimi, şekillendirme fazı boyunca) [HESAP]:

- f = m·a_r − K̄_p·e − K̄_v·e_v (+ m·g z) kalıntısının RMS değeri x'te 3.1e-7 N, y'de 1.2e-6 N, z'de
  2.9e-5 N.
- uavpos `yd`, yazılan p_r'ye satırların %54'ünde birebir eşit. Kalan satırlar bir önceki yazımı tutuyor:
  RMS 5.5 mm, yani bir yazım periyodu gecikme.

**Sonuç [HESAP]:** c ≈ 1. Uygulama, uavpos girişinde denklemi doğru üretiyor. Beklenen ~0.45, komut ile
hedef arasında değil; §3'teki gibi kuvvet ile duvar saatinde ölçülen hareket arasında.

## 2. Kazançlar

| | Kpxy | Kpz | Kvxy | Kvz | Kixy | Kiz |
|---|---|---|---|---|---|---|
| önce (06a setup sonrası) [ÖLÇÜM] | 5 | 25 | 7 | 18 | 0 | 1 |
| `set_servo_gain` ile yazılan [ÖLÇÜM] | 5 | 25 | 7 | 18 | 0 | 0 |
| `get_servo_parameters` geri okuma [ÖLÇÜM] | 5 | 25 | 7 | 18 | 0 | 0 |
| şekillendirmede kullanılan K̄ (ölçüt dosyası) | 5 | 25 | 7 | 18 | 0 | 0 |

**Ne zaman.** Yazma ve geri okuma, `setup` olayının bitişi (wall 1795635669.421) ile `start` olayının
başlangıcı (wall 1795635669.433) arasındaki 11.6 ms içinde yapıldı [ÖLÇÜM: events.json]. Bu,
06a `start()` çağrısından önce.

**Uçuş sırasında geri okuma yok.**

- t05b `get_servo_parameters`'ı yalnızca bu tek noktada çağırıyor.
- 06a `start()` `set_servo_gain` çağırmıyor [ÖLÇÜM: kaynak].
- Uygulanan kazancın uçuş içi kanıtı, uavpos.log üzerinde serbest en küçük kareler fit'i
  f = −Kp·e − Kv·e_v (z'de + sabit) [HESAP]. a_d şekillendirme boyunca sıfır olduğu için kütle terimi
  çıkarıldı.

| Segment | x: Kp / Kv | y: Kp / Kv | z: Kp / Kv / sabit | Kalıntı RMS |
|---|---|---|---|---|
| K_y = 5 | 5.0000 / 7.0000 | 5.0000 / 7.0000 | 25.000 / 18.000 / 26.6832 N (= 2.72·9.81) | 3e-7 / 8e-7 / 2.9e-5 N |
| K_y = 10 | 5.0000 / 7.0000 | 5.0000 / 7.0000 | 25.000 / 18.000 / 26.6832 N | 3e-7 / 1.5e-6 / 2.9e-5 N |

z sabitinin üstüne bir integral terimi eklenmiyor. Bu, Kiz = 0'ın uygulandığını gösteriyor [HESAP].
**Kazançlar uygulanmış. c'yi açıklayacak bir kazanç farkı yok.**

## 3. Kütle, bitki ve zaman ölçeği

### 3.1 Kütle

- `params.MASS` = 2.72 kg.
- SDF `noc-tilthex` = 2.73 kg (2.3 + ee 0.01 + 6 × 0.07). Bu model `sim_noc.sh`'nin yüklediği model.
- 06a'nın `mrsim-tilthex` modelinde ee kütlesi yok ve toplam 2.72 kg.
- Fark 0.01 kg. Etkisi: ω_n × √(2.72/2.73) = 0.998, **%−0.18** [HESAP]. 0.67 çarpanının yanında önemsiz.

**Hover'dan etkin kütle** (çapraz kontrol): iki 5 s'lik hover penceresi, iki K_y değişiminden hemen önce.
Statik denge zaman ölçeğinden bağımsız.

| Kaynak | Etkin kütle |
|---|---|
| ölçülen rotor hızları → `compute_G` → optitrack tutumuyla dünya Fz, sonra /g | **2.743 kg** [HESAP] |
| uavpos `fz`, sonra /g (ortalama e_z = −7.0 mm, 25·e_z = 0.175 N) | **2.735 kg** [HESAP] |

İkisi de SDF'teki 2.73 kg'dan %0.2–0.5 uzakta [HESAP].

### 3.2 Thrust katsayısı ve eksenler

- **cf:** SDF `<cf>` = 9.9016e-4 N/Hz². `params.CF`, `compute_G` varsayılanı ve 06a `CF` (uavatt'a
  verilen) aynı değer: **eşit** [ÖLÇÜM: dosyalar].
- **Eksenler:** SDF'teki her rotorun itki ekseni (eklem ekseni 0 0 −1, rotor pozuyla döndürülmüş) ile
  `compute_G` (rx = −21.2°, ry = −18.7°) arasındaki en büyük bileşen farkı **9.5e-4** [HESAP]. Eğim 27.98°.
  CLAUDE.md'de "doğrulanmamış" diye geçen eşleme bu ölçüde doğru [HESAP].

### 3.3 vfxy, vfz, vtxy, vtz

`/opt/openrobots/share/doc/mrsim-gazebo/README.adoc` (container'da salt okundu) [ÖLÇÜM: doküman]:

- Bunlar pervanelerin yapıda oluşturduğu **titreşimlerin genliği**. Kuvvet için cf'ye, tork için ct'ye
  göre **birimsiz oranlar**: 0.5, itki genliğinin %50'si demek.
- Radyal bileşen pervane periyoduyla, eksenel bileşen iki katı periyotla sinüs. Her rotor eklemine
  uygulanıyor.
- **Viskoz sürtünme değiller.**

Hover'da rotorlar 71.4 Hz'de dönüyor [ÖLÇÜM]. Titreşim frekansları 71 Hz (radyal) ve 36 Hz (eksenel).
y dinamiğinin frekansı ~0.15–0.3 Hz. Sıfır ortalamalı, hıza bağlı olmayan bu terimin **ζ'ya katkısı 0**
[KESTİRİM: doküman modeline göre].

### 3.4 Momentum dengesi

Her y basamağının 8 s'lik penceresi 0.5 s'lik pencerelere bölündü. Her pencerede m·(v(t+T) − v(t)),
F'nin T boyunca impulsuyla karşılaştırıldı. Model: eğim + sabit bozucu kuvvet. v, optitrack y'sinden
0.1 s merkezi farkla alındı [HESAP].

| Basamak | rotor kuvveti: eğim / R² | uavpos komutu: eğim / R² |
|---|---|---|
| 0 → 0.3, K_y = 5 | 0.441 / 0.76 | 0.448 / 0.72 |
| 0.3 → 0, K_y = 5 | 0.415 / 0.66 | 0.420 / 0.59 |
| 0 → 0.3, K_y = 10 | 0.473 / 0.86 | 0.466 / 0.81 |
| 0.3 → 0, K_y = 10 | 0.435 / 0.91 | 0.452 / 0.88 |
| z, kalkış (yerden kesildikten sonra) | – | 0.565 / 0.81 |

Rijit bir cisimde bu eğimin 1 olması gerekir. Hover'daki dikey denge kütleyi 2.73–2.74 kg veriyor (§3.1).
Kuvvet uygulanıyor ama duvar saatine göre hareket, kuvvetin ~0.45'i kadar.

### 3.5 Zaman ölçeği (en olası neden)

Jiroskop (rotorcraft `imu_w*`) simülasyonun kendi açısal hızını raporluyor. Optitrack pozu ise duvar
saatiyle damgalanıyor. Simülasyon gerçek zamanda koşuyorsa d(açı)/dt_duvar = jiroskop. Simülasyon duvar
saatinin s katı hızla ilerliyorsa eğim s olur.

| Ölçü | s |
|---|---|
| üç eksen birlikte, 0.1 s hızlar | **0.690** (R² 0.943) [HESAP] |
| x / y / z ayrı | 0.692 / 0.693 / 0.687 [HESAP] |
| yaw, 0.5 / 2 / 5 s'lik açı değişimi ↔ ∫jiroskop | 0.685 / 0.695 / 0.697 [HESAP] |
| 5 s'lik pencereler, uçuş boyunca (10 pencere) | 0.674–0.718 [HESAP] |

- Uzun pencerede de sonuç 0.70. Filtre veya gecikme bu oranı uzun pencerede üretemez.
- Sensör veri hızları duvar saatinde: optitrack 100.0 satır/s, IMU medyan 1048 Hz [ÖLÇÜM]. Pozlar
  zamanında geliyor, ama simülasyon durumu yavaş ilerliyor. Bu, Gazebo'nun **real-time factor ≈ 0.69**
  ile koştuğunu gösteriyor [KESTİRİM].
- Dünya dosyası RTF = 1 istiyor (`max_step_size` 0.002, `real_time_update_rate` 500) [ÖLÇÜM: dosya].

**Mekanizma [KESTİRİM].** Kontrolcüler (genom, 1 kHz) ve pom duvar saatinde çalışıyor. Bitki
simülasyon zamanında.

- Simülasyon zamanında konum geri beslemesi K değişmiyor.
- Hız, duvar saatli konumlardan geliyor: v_ölçülen = s·v_sim. Etkin sönüm s·K_v oluyor.
- Simülasyon zamanında ω_n = √(K/m) ve ζ = s·ζ_tasarım.
- Duvar saatinde ω_n,duvar = s·√(K/m), ζ değişmez.
- Duvar saatinde eşdeğer kuvvet çarpanı c = s².

| | Öngörü (s = 0.690, fit yok) | Ölçülen [HESAP] |
|---|---|---|
| ω_n / √(K_y/m) | **0.690** | K_y = 5: 0.719, 0.636 (ortalama 0.677); K_y = 10: 0.680, 0.641 (ortalama 0.661) |
| ζ | **0.345** | 0.327, 0.367, 0.317, 0.323 |
| ω_n oranı, K_y 10 / 5 | √2 = 1.41 | 1.38 |
| eşdeğer c = s² | **0.477** | momentum eğimi 0.415–0.473; senin beklentin ≈ 0.45 |

Öngörüler [KESTİRİM]. `steps_rtf.png`: dört basamak; tasarım modeli ile s = 0.69 modeli ölçümün
üzerinde. y0 yazım anındaki y, son değer y_d; parametre fit'i yok. s = 0.69 modeli ölçümü belirgin
biçimde daha iyi izliyor.

**Açık gözlem.** Basamaklardan önce durağan y, y_d'den 1.5–7 cm sapıyor (fit y0: 0.074 / 0.317 / 0.033 /
0.315 m) [ÖLÇÜM]. Statik bir sapma zaman ölçeğiyle açıklanamaz. Bu sapma bu raporda incelenmedi.

## 4. Döngü periyodu

Probe, `t_mono`'yu her döngünün **sonunda** (izleme okumalarından sonra) kaydediyor. Ön kayıtlı metin
"cycle-start interval" diyor, ama ölçülen aralık şu: (k döngüsünün sonundan sonraki uyku) + (k+1
döngüsünün işi). Döngü başlangıcı `t_read_wall`.

| Aralık | ortalama | p95 | maks | > 25 ms | > 30 ms |
|---|---|---|---|---|---|
| `t_mono`, döngü sonu (kapı bununla değerlendirildi) | 20.00 | **27.45** | 43.0 | 430 | **48** |
| `t_read_wall`, döngü başlangıcı | 20.00 | **21.19** | 26.0 | 1 | **0** |
| `t_write_wall`, yazım anı | 20.00 | 24.16 | 31.4 | 89 | 2 |

Bütün süreler ms, [HESAP] (zaman damgaları [ÖLÇÜM]).

**48 uzun aralığın ayrıştırılması.** Her biri, k+1 döngüsünün işindeki fazlalığa göre sınıflandı:
bileşen değeri eksi o bileşenin medyanı, en büyüğü seçildi.

| Bileşen | medyan | p95 | uzun aralıklarda baskın olduğu sayı |
|---|---|---|---|
| izleme okumaları (`uav_input` ve `rotor_meas`, yazımdan sonra) | 1.78 ms | 6.56 ms | **29** |
| yazma (`pub`) | 1.34 ms | 4.45 ms | **11** |
| pom okuma | 1.69 ms | 4.90 ms | **8** |
| şekillendirme hesabı | 0.56 ms | – | 0 |
| uyku / zamanlama | 13.2 ms | – | **0** |

- Döngüler zamanında başlıyor: en büyük gecikme (`late_s`) 6.6 ms, kaçan slot yok [HESAP].
- Uzun `t_mono` aralıklarının hepsinde önceki uyku normal (13.7–19.4 ms). Uzayan, sonraki döngünün iş
  süresi.

**Öneriler (uygulanmadı):**

1. **Ölçüm noktası.** Döngü başlangıç zamanını `time.monotonic()` ile döngünün **başında** kaydet. Bu
   ölçüt değişikliği değil, metindeki tanımın doğru uygulanması. Ama t05b ölçütü dondurulduğu için
   yeniden uçuşta yeni bir ön kayıt gerekir.
2. **Okumaları birleştir veya kritik yoldan çıkar.**
   - `uav_input` ve `rotor_meas` izleme okumalarını ayrı bir thread'e al, ya da 50 Hz yerine 10–20 Hz'de
     oku. rotorcraft motor verisi zaten 20 Hz (`motor_rate` 20.7 Hz [ÖLÇÜM]).
   - pom okuması ve yazım ana döngüde kalsın.
   - Üç okumayı eşzamanlı (thread havuzu) yapmak gidiş-dönüşleri üst üste bindirir.
3. **Zamanlama.**
   - Zamanlayıcıyı `time.time()` yerine `time.monotonic()` / `perf_counter` tabanlı mutlak hedefe bağla.
   - Hedefe ~1 ms kala `sleep` yerine kısa bir spin kullan.
   - Yazımı hep aynı ofsette yap: pom okumasından hemen sonra. Bu zaten böyle.

## 5. x kayması: null dağılımı

**Ön kayıtlı istatistik:** |x̄[t_c, t_c+5 s) − x̄[t_c−5 s, t_c)|, pom x, 50 Hz.

**Null örneklemi:** bitişik pencere çiftleri. t_c, 10 s'lik aralığın tamamının tek bir sabit-K_y
diliminde kaldığı konumlardan düzgün dağılımla seçildi:

- K_y = 5 diliminde t_c ∈ [17, 30] s
- K_y = 10 diliminde t_c ∈ [40, 55] s

Nominal zaman, dilim uzunluğuyla ağırlıklı. 1000 çift, `seed = 0` [HESAP].

| | Değer |
|---|---|
| \|Δx̄\| medyan / p90 / p95 / maks | 1.18 / 2.53 / 2.67 / 3.61 cm |
| gözlenen \|Δx̄\| (5 → 10 değişimi, 35 s) | 1.75 cm |
| **gözlenen değerin yüzdeliği** | **79.9** |
| 1 cm eşiğini aşan çift oranı | %61.4 |

**Uyarı.** Bu uçuşta K_y'nin sabit kaldığı ve y basamağı içermeyen 10 s'lik bir aralık yok. Bu yüzden
null çiftlerinin **%100'ü bir y basamağı içeriyor**. Ölçülen iki değişim penceresinde ise basamak yok.

- Null dağılımı, y basamağından x'e geçen hareketle şişmiş olabilir.
- Gözlenen değerin yüzdeliği bu yüzden olduğundan düşük görünebilir.
- Temiz bir null için basamaksız bir hover uçuşu gerekir, ya da t05a gibi başka bir uçuşun logları.
  İstendiği gibi yalnızca bu uçuş kullanıldı.

Yine de: bu uçuşta 1 cm eşiği, K değişimi olmayan pencerelerin çoğunda aşılıyor. Ölçüt, bu gürültü
düzeyinde K_y'nin x'e etkisini ayırt edemiyor [HESAP].

---

## En olası neden ve önerilen en küçük düzeltme

**En olası neden [KESTİRİM, §3.5].**

- Gazebo, t05b uçuşunda gerçek zamanın ~0.69 katı hızla koştu (RTF ≈ 0.69). Kontrolcüler ve kestirim
  ise duvar saatinde çalıştı.
- Bu tek sayı şunları birlikte açıklıyor:
  - ω_n oranı (0.69 öngörü, 0.66–0.68 ölçülen)
  - ζ (0.345 öngörü, 0.32–0.37 ölçülen)
  - momentum eğimi (0.477 öngörü, 0.42–0.47 ölçülen)
  - K_y'ler arasındaki doğru √2 oranı
- Şekillendirme ve uavpos denklemi doğru üretiyor (c = 0.99). Kazançlar uygulanmış. Kütle, cf ve eksenler
  doğru.

**Bunun t05b dışındaki sonuçlara etkisi [KESTİRİM].** Önceki uçuşların RTF'si ölçülmedi.

- Statik sonuçlar (t02–t04 temas kuvveti, F = d0/(1/Kpxy + 1/K_x)) zaman ölçeğinden bağımsız.
- Zamana bağlı her şey (rampa hızı N/m/s, dinamik yanıtlar, gecikmenin bitki dinamiğine oranı) duvar
  saatinde. Simülasyon zamanına çevrilmeleri gerekebilir.

**Önerilen en küçük düzeltme (uygulanmadı, onayını bekliyor):**

1. **Önce ölç, kod değiştirmeden.** Simülasyon açıkken container'da şunu çalıştır:

   ```
   gz topic -e -t /stats -n 5
   ```

   Çıktıdaki `real_time_factor` hover sırasında ~0.69 ise neden doğrulanmış olur.
2. **Simülasyonu RTF ≈ 1'e getir.** `noc/experiments/sim_noc.sh`'de `gz sim $gz_world` satırını
   `gz sim -s -r $gz_world` yap: GUI'siz sunucu, hemen oynatır. GUI gerekirse ayrı bir terminalde
   `gz sim -g` açılabilir. Tek satırlık değişiklik. 06a'nın `simulation.sh`'sine dokunulmaz.
   - Bunun RTF'yi 1'e çıkarıp çıkarmadığı **bilinmiyor**. Ölçülmesi gerekiyor.
3. **Ön uçuş kapısı ekle.** Hover'da 5 s boyunca jiroskop ↔ optitrack eğimiyle (bu rapordaki yöntem) veya
   `/stats`'tan RTF ölç. RTF < 0.95 ise uçuşu başlatma ve `meta.json`'a yaz.
4. Ardından t05b'yi **aynı ön kayıtlı ölçütlerle** yeniden uç.

Kontrolcüyü veya kazançları s'ye göre ölçeklemek önerilmiyor: s yüke bağlı ve uçuştan uçuşa değişebilir.

**Hangisini uygulayayım?** 1 yalnızca senin çalıştıracağın bir komut. 2 ve 3 kod değişikliği.
