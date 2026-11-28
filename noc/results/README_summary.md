# Optimizasyon için doğrulanmış girdiler

Tarih 2026-11-09. Her satırda kaynak rapor ve rapor commit'i var.

**Tür etiketleri**

| Etiket | Anlamı |
|---|---|
| **ÖLÇÜLEN-F/T** | Gazebo force_torque sensörü (`ee_joint`). Kontrol zincirinden bağımsız tek kuvvet ölçümü. |
| **ÖLÇÜLEN-LOG** | Doğrudan loglanan veya geri okunan değer (zamanlama, parametre, konum). |
| **KESTİRİM** | Kontrol zincirinden kuvvet: uavpos `fx` (kuasi-statik) veya WO `efx`. Ölçüm değildir. |
| **HESAP** | Modelden veya loglardan offline türetilmiş değer. |

**Uçuşlar**

| Koşu | Rapor | Rapor commit | Uçuş kodu | Kapı |
|---|---|---|---|---|
| t02 (K_x basamak) | `02_live_k.md` | `4a848f7` (sonuç dosyaları `be511f3`) | `921cf13` | A: KALDI |
| t03 (K_x rampa) | `03_k_ramp.md` | `be511f3` | `cd05d95` | A2: GEÇTİ |
| t04 (F/T) | `04_ft_check.md` | `95dd080` | `ed28b44` | B1: GEÇTİ |
| 04b (t04 logları, uçuşsuz) | `04b_impulse_origin.md` | `a3e63a7` | – | kapı dışı |

Temel config: `noc/config/af_on_baseline.json` (`b39a541`).

## 1. Karar değişkeni: K_x

| Girdi | Değer | Tür | Kaynak | Commit |
|---|---|---|---|---|
| Canlı değişim çalışıyor | t02: 205/205 çağrı geri okundu, 6100/6100 döngüde `af.K_x` = hedef | ÖLÇÜLEN-LOG | `02_live_k.md` Kapı A | `4a848f7` |
| Rampada uygulanan K | t03: 100/100 çağrı, 5300/5300 döngü hedefle aynı | ÖLÇÜLEN-LOG | `03_k_ramp.md` C2 | `be511f3` |
| Denenen aralık | K_x = 10–20 N/m; **dışı denenmedi** | ÖLÇÜLEN-LOG | `02_live_k.md`, `03_k_ramp.md` | `4a848f7`, `be511f3` |
| Servo kesintisi | yok: çağrı pencerelerinde uavpos.log boşluğu ≤ 13.7 ms | ÖLÇÜLEN-LOG | `02_live_k.md` Kapı A | `4a848f7` |

## 2. Kuvvet modeli: F = d0 / (1/Kpxy + 1/K_x), Kpxy = 5

d0 = referans − gövde konumu, x'te.

| Girdi | Değer | Tür | Kaynak | Commit |
|---|---|---|---|---|
| Öngörü, K_x = 10, d0 = 0.184 | 0.613 N | HESAP | `04_ft_check.md` §4 | `95dd080` |
| **F/T doğrulaması, K_x = 10** | **0.616 N**, %95 GA 0.540–0.697 N; model farkı −%0.4 | ÖLÇÜLEN-F/T (tek uçuş) | `04_ft_check.md` §4 | `95dd080` |
| Aynı veri, ön kayıtlı 2 s zaman zarfı | 0.574 N; model farkı +%6.8 | ÖLÇÜLEN-F/T | `04_ft_check.md` §2, §4 | `95dd080` |
| d0 ölçülen (t04, temas) | 0.1843 ± 0.0019 m | ÖLÇÜLEN-LOG | `04_ft_check.md` §4 | `95dd080` |
| K_x = 10–20, fx ile karşılaştırma | hata −%6.5 … −%0.4 (F = 0.573–0.733 N) | KESTİRİM | `02_live_k.md` §3, `03_k_ramp.md` §4 | `4a848f7`, `be511f3` |
| WO efx (t04 temas) | −0.650 N; F/T'den fark −0.034 N, GA sıfırı içeriyor | KESTİRİM | `04_ft_check.md` §3.1 | `95dd080` |
| −uavpos fx (t04 temas) | −0.608 N; F/T'den fark +0.008 N, GA sıfırı içeriyor | KESTİRİM | `04_ft_check.md` §3.1 | `95dd080` |

**Doğrulamanın kapsamı:** F/T ile tek çalışma noktası (K_x = 10, d0 = 0.184, Kpxy = 5), çözünürlük yaklaşık ±%13. K_x = 12–20 yalnızca kontrol zincirindeki fx ile karşılaştırıldı. Kpxy hiç değiştirilmedi.

## 3. Kısıt: K_x değişimi rampa ile

| Girdi | Değer | Tür | Kaynak | Commit |
|---|---|---|---|---|
| Basamakta fx sıçraması (ΔK = 2–5 N/m) | çağrı başına 0.064–0.143 N; 4/5 değişimde bayrak | ÖLÇÜLEN-LOG | `02_live_k.md` §2 | `4a848f7` |
| Sıçrama modeli | Δfx ≈ m·ΔK·\|dev\|/M_af (öngörü 0.065–0.141 N) | HESAP | `02_live_k.md` §2 | `4a848f7` |
| Denenen rampa | **10 N/m/s**, 0.2 N/m/çağrı, 50 Hz, 1 s (10 ↔ 20); başka hız denenmedi | ÖLÇÜLEN-LOG | `03_k_ramp.md` | `be511f3` |
| Rampada çağrı başına \|Δfx\| | medyan 0.0053 N, maks. 0.034 N | ÖLÇÜLEN-LOG | `03_k_ramp.md` §2 | `be511f3` |
| Rampa penceresinde maks. \|Δfx\| | 0.036 N ve 0.053 N (sınır 0.064 N) | ÖLÇÜLEN-LOG | `03_k_ramp.md` §2 | `be511f3` |
| Rampada maks. \|Δxd\| | K fazında 0.26 mm (sınır 1 mm) | ÖLÇÜLEN-LOG | `03_k_ramp.md` §3 | `be511f3` |

Not: Pencere bazlı sınırın ayırt etme gücü düşük; t03 gürültüsünde bir pencerenin geçme olasılığı yaklaşık %83 [HESAP]. Asıl kanıt çağrı başına adım.

## 4. Ulaşılabilir kuvvet aralığı

Tablo tamamen seri modelden **HESAP**. Model, denenen noktaların dışına uzatılıyor.

| Girdi | Değer | Tür | Kaynak | Commit |
|---|---|---|---|---|
| Üst sınır, d0 = 0.184, Kpxy = 5, K_x → ∞ | **0.92 N** (= d0·Kpxy) | HESAP | bu dosya; model `04_ft_check.md` §4 | `95dd080` |
| Denenen aralık K_x = 10–20 | 0.613–0.736 N | HESAP | `03_k_ramp.md` §4 | `be511f3` |
| 2 N hedefi | **mevcut d0 ve Kpxy ile ulaşılamaz** | HESAP | bu dosya | `95dd080` |

2 N için gereken değerler [HESAP]:

| K_x [N/m] | Gereken d0 (Kpxy = 5) | Gereken Kpxy (d0 = 0.184 m) |
|---|---|---|
| 10 | 0.600 m | **yok** (K_x > 10.87 gerekir) |
| 12 | 0.567 m | 115.4 |
| 15 | 0.533 m | 39.5 |
| 20 | 0.500 m | 23.8 |
| → ∞ | 0.400 m | 10.9 |

Gövde temas konumu x ≈ 1.366 m [ÖLÇÜLEN-LOG, t04 pom], dolayısıyla d0 = 0.5 m için referans x ≈ 1.87 m olur [HESAP]. Bu d0 ve Kpxy değerleri uçurulmadı. Kararlılık, doyma ve 3.5 N güvenlik sınırı (`flight.SAFETY`) bu tabloda değerlendirilmedi.

## 5. Zamanlama

| Girdi | Değer | Tür | Kaynak | Commit |
|---|---|---|---|---|
| `set_af_parameters` p95 (ΔK = 0, n = 200) | 6.01 ms (maks. 7.85) | ÖLÇÜLEN-LOG | `02_live_k.md` §5 | `4a848f7` |
| `set_af_parameters` p95 (rampa, n = 100) | 8.18 ms (maks. 11.7) | ÖLÇÜLEN-LOG | `03_k_ramp.md` §6 | `be511f3` |
| `get_af_parameters` p95 | 4.01 ms (t02), 7.26 ms (t03) | ÖLÇÜLEN-LOG | `02_live_k.md` §5, `03_k_ramp.md` §6 | `4a848f7`, `be511f3` |
| Döngü periyodu | nominal 20 ms (50 Hz); dt p99 25.3 ms (t02), 29.9 ms (t03) | ÖLÇÜLEN-LOG | `02_live_k.md` §5, `03_k_ramp.md` §6 | `4a848f7`, `be511f3` |
| `phynt.set_wo_zero` | 2.5 s bloklar (uçuş başında bir kez) | ÖLÇÜLEN-LOG | `02_live_k.md` §5, `03_k_ramp.md` §6 | `4a848f7`, `be511f3` |
| RTF | uçuş 0.680, temas 0.645 (yalnız t04; t02/t03'te sim zamanı kaydı yok) | ÖLÇÜLEN-LOG | `04_ft_check.md` C2, `04b_impulse_origin.md` | `95dd080`, `a3e63a7` |

Kontrol wall-clock'ta, tesis sim zamanında çalışıyor; RTF 0.64'te wall-clock hızları sim zamanında yaklaşık 1/RTF kat büyük [HESAP].

## 6. Bilinen sınırlamalar

| Sınırlama | Durum | Tür | Kaynak | Commit |
|---|---|---|---|---|
| **Rijit temas** | Motor DART; `kp/kd/min_depth` okunmuyor. Duvar pratikte rijit. | kaynak kod ve ikili dosya | `04b_impulse_origin.md` §5 | `a3e63a7` |
| Darbeli F/T | ~29 Hz, çoğu 1–2 fizik adımı, tepe −50 N; medyan ≈ 0 | ÖLÇÜLEN-F/T | `04b_impulse_origin.md` §1 | `a3e63a7` |
| Uç duvardan ayrılıyor | boşluk 2.3 mm'ye kadar | ÖLÇÜLEN-LOG (opti) | `04b_impulse_origin.md` §4 | `a3e63a7` |
| **Darbelerin kökeni kesin ayrılmadı** | 04b: darbe şekli DART rijit temasından, ortalama kuvvet kontrolden. Kontrol varyantlarıyla test edilmedi; t06 yapılmayacak (karar 2026-11-09). Optimizasyon ortalama kuvvet üzerinden. | sınırlama | `04b_impulse_origin.md` §6 | `a3e63a7` |
| İlk çarpma | yaklaşık 350 N (−349.7 N, 2 s temas goto) | ÖLÇÜLEN-F/T | `04b_impulse_origin.md` §3 | `a3e63a7` |
| Maneuver duvar saatinde | RTF ≈ 0.64; komut hızı sim zamanında yaklaşık 1.56 kat büyük | HESAP | `04b_impulse_origin.md` §2, §3 | `a3e63a7` |
| **Ölçüm kuralı** | Kuvvet = sim zamanına hizalı, 0.5 s hareketli ortalamalı F/T normal kuvveti; ham F/T yalnız tanı için. Filtre sonrası fx ile RMSE 0.22 N. | kural | `README.md`, `04_ft_check.md` §3.3 | bu commit, `95dd080` |
| **Oturma süresi ölçülemedi** | Güvenilir değer yok. Örnekler: basamak 1.87–2.47 s (t02), rampa 1.02 s ve ≥ 9.96 s censored (t03), geçiş başına tek örnek. | ÖLÇÜLEN-LOG, gürültü ile örtülü | `02_live_k.md` §4, `03_k_ramp.md` §5 | `4a848f7`, `be511f3` |
| Oturma modeli | %2 oturma: K = 10 için ≈ 4.1 s, K = 20 için ≈ 2.8 s | HESAP | `03_k_ramp.md` §5 | `be511f3` |
| **B sabit** | 14.14 N·s/m; K_x değişince güncellenmedi | ÖLÇÜLEN-LOG | `02_live_k.md` başlık | `4a848f7` |
| Sönüm oranı | K = 20'de ζ = 0.71 (K = 10'da 1.0) | HESAP | `02_live_k.md` §3 | `4a848f7` |
| WO–fx farkı | Tutmadan tutmaya 0.0–0.1 N değişiyor; AF sapması WO'yu izliyor | KESTİRİM | `02_live_k.md` §3, `03_k_ramp.md` §4 | `4a848f7`, `be511f3` |
| Gecikme | F/T'ye göre WO ve fx gecikmesi belirlenemedi | ÖLÇÜLEN-F/T, yöntem sınırlı | `04_ft_check.md` §3.2 | `95dd080` |
| Kapı A | Tanım gereği KALDI; ölçüt sonradan değiştirilmedi | – | `02_live_k.md` | `4a848f7` |

## 7. Kapı K1 özeti (2026-11-28)

Bu bölüm 2026-11-28'de eklendi. Kaynak raporlar ve ölçüt dosyaları değiştirilmedi. Etiketler tablodakiler; ek olarak **DOK** = doküman/SDF/06a kaynak değeri, **KOD** = kod değişikliği (uçuşla doğrulanmadı).

**Koşular**

| Koşu | Rapor | Rapor commit | Uçuş kodu | Ön kayıtlı sonuç |
|---|---|---|---|---|
| t05 (sabit K impedance, K = K̄) | `05_impedance_baseline.md` | `f412298` | `3355308` | GEÇTİ |
| t05b (referans şekillendirme, K_y basamak) | `05b_ref_shaping.md`, tanı `05b_diagnosis.md` | `64fc835`, `4fe4add` | `66c1a20` | KALDI |
| t06 (K_x taraması 4–12 N/m) | `06_k_sweep.md` | `ded0501` | `df96d85` | KALDI (yalnız C3) |
| 06 tanı (t05/t06 logları, uçuşsuz) | `06_diagnosis.md` | `87d845b` | – | kapı dışı |

| Girdi | Değer | Tür | Kaynak | Commit |
|---|---|---|---|---|
| **t05 kalıcı kuvvet** | **0.911 N** (0.5 s MA medyanı, temasın son 10 s sim'i, n = 5000) | ÖLÇÜLEN-F/T | `05_impedance_baseline.md` C2 | `f412298` |
| t05 öngörü | **0.920 N** = Kpxy·d₀ = 5 × 0.184 (ön kayıtlı d₀) | HESAP | `05_impedance_baseline.md` C2 | `f412298` |
| t05 fark | −1.0 % (sınır ±15 %) → C2 GEÇTİ | HESAP | `05_impedance_baseline.md` C2 | `f412298` |
| t05 d₀ ölçülen | 0.1811 ± 0.0021 m | ÖLÇÜLEN-LOG (pom) | `05_impedance_baseline.md` özet | `f412298` |
| **t06 C2, seviye kuvveti** | **5/5 seviye GEÇTİ**: \|F_meas − K_x·d₀_meas\| / K_x·d₀_meas = +7.3, +0.3, −1.2, −0.9, −1.4 % (L1–L5, K_x = 4, 6, 8, 10, 12; sınır 10 %; her seviye 4000 örnek) | F_meas ÖLÇÜLEN-F/T, d₀_meas ÖLÇÜLEN-LOG, fark HESAP | `06_k_sweep.md` C2 | `ded0501` |
| t06 F_meas | 0.780, 1.079, 1.368, 1.663, 1.971 N (L1–L5) | ÖLÇÜLEN-F/T | `06_k_sweep.md` | `ded0501` |
| **t06 C3 KALDI** | tepe **93.37 Hz** (rotor 2, t = 13.86 s), sınır 0.9·wmax = 90.0 Hz | ÖLÇÜLEN-LOG (rotorcraft.log) | `06_k_sweep.md` C3, `06_diagnosis.md` §1 | `ded0501`, `87d845b` |
| C3 nedeni | 90 Hz üstü örneklerin hepsi **serbest goto x 0 → 1.2 m** içinde (t = 10.57 ve 13.86–13.96 s, frenleme), K_x = K̄ = 5; tarama 44 s'de başlıyor | ÖLÇÜLEN-LOG (rotorcraft.log, npz loop.K, olaylar) | `06_diagnosis.md` §1 | `87d845b` |
| C3, K'dan bağımsız | rampa ve tutma boyunca maks. 89.51 Hz (K_x 12'ye kadar); t05 maks. 89.17 Hz aynı goto'nun aynı anında (rotor 2) | ÖLÇÜLEN-LOG | `06_diagnosis.md` §1 | `87d845b` |
| **t05b KALDI, ana neden RTF** | ω_n oranı ω_n,fit/√(K_y/m) = 0.677 (K_y = 5) ve 0.661 (K_y = 10), sınır 1 ± 0.20; ζ 0.32–0.37 (tasarım 0.5) | HESAP (log fit, duvar saati) | `05b_ref_shaping.md`, `05b_diagnosis.md` özet 3 | `64fc835` |
| t05b RTF | **0.690** (optitrack açı türevi / jiroskop, R² 0.94); beklenen oran = RTF = 0.69, ζ = 0.5·RTF = 0.345 | RTF HESAP, beklenen KESTİRİM | `05b_diagnosis.md` özet 3 | `64fc835` |
| t05b kuvvet yasası | uavpos f_y ile K_y(y_d − y) + K_vy(v_d − v) eğimi 0.994 / 0.992, R² ≥ 0.996 → şekillendirme komut tarafında doğru | HESAP | `05b_diagnosis.md` özet 1 | `64fc835` |
| t05b diğer KALAN satırlar | döngü periyodu p95 27.45 ms (sınır < 25 ms); K_y 5 → 10'da x kayması −0.0175 m (sınır 0.01 m) | ÖLÇÜLEN-LOG / HESAP | `05b_ref_shaping.md` | `4fe4add` |
| **Pitch bulgusu** | temasta pitch **3.3° (L1) → 8.2° (L5)** (tablo: 3.28°, 8.17°); gövde x değişimi +15.2 mm'nin +15.4 mm'si pitch'ten, uç −0.28 mm → d₀(K) düşüşü pitch'ten | pitch ÖLÇÜLEN-LOG (pom), ayrıştırma HESAP | `06_diagnosis.md` §2 | `87d845b` |
| K_q | **≈ 4 N m/rad**: temasta t_y/e_ry = 3.94, 3.98, 3.98, 3.96, 4.01 (L1–L5); 06a Kqxy = 4 | oran HESAP (uavatt.log), Kqxy DOK | `06_diagnosis.md` §2 | `87d845b` |
| Pitch modeli | θ ≈ τ_temas / K_q; τ = F/T torku (L5: 0.561 N m → 8.04°); 0.125·F tek başına 3.49° verir | HESAP | `06_diagnosis.md` §2 | `87d845b` |
| WO bias, sorun | set_wo_zero penceresinde robot durağan hover'da değildi; bias x −0.132 N (t05), +0.224 N (t06): ters işaret; FREE1'de dış kuvvet yokken WO x +0.257 / −0.260 N | ÖLÇÜLEN-LOG (get_wo_parameters, npz ext_wrench) | `06_diagnosis.md` §4 | `87d845b` |
| **WO sıfırlama düzeltmesi** | ortak çalıştırıcı (`noc/common/impedance_flight.py` `WoZeroGate`): planlanan zamandan itibaren \|pom vel\| < 0.02 m/s ve \|p − p_d\| < 0.01 m en az 2 s sürünce `set_wo_zero(ack)`; olmazsa en fazla 10 s sonra yine çağrılır (`timeout`). Bekleme süresince senaryo saati durur, sonraki olaylar o kadar kayar. Koşul, bekleme, hız ve kayma `meta.json` → `wo_zero`, `scenario` (kaymış), `scenario_planned`. Testler: `noc/tests/test_wo_zero.py` (sahte genomix). Konum koşulu sonradan eklendi: t05/t06 sıfırlama pencerelerinde ortalama v_x 0.013 / 0.010 m/s (hız eşiğinin altında) iken e_x ±0.03 m idi | KOD (uçuşla doğrulanmadı) | `noc/tests/test_wo_zero.py` | `477fc22` + konum koşulu commit'i |
| Rotor ölçütü kuralı | bundan sonraki uçuş ölçüt dosyalarında rotor hızı ölçütü faz bazında (serbest uçuş ve temas ayrı); mevcut t03–t06 dosyaları değişmedi. Kural: `noc/common/criteria_rules.py`, şablon `noc/config/criteria_template_rotor_by_phase.json`, analiz `noc/analysis/rotor_phase.py` | KOD | `noc/tests/test_criteria_rules.py` | `b273849` |

**Not:** t05 ve t06'nın kuvvet sonuçları statik; RTF'den bağımsız (t05 /stats 0.721 → 0.608, t06 0.622 → 0.715 [ÖLÇÜLEN-LOG]). t05b'nin ω_n/ζ değerleri duvar saatinde; RTF ile birlikte yorumlanmalı. WO sıfırlama düzeltmesinin bias'ı düzelttiği henüz bir uçuşla gösterilmedi.
