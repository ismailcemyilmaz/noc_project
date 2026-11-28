# 07a: Formülasyon A (horizon'lu doğrusal MPC), acados, çevrimdışı

Durum: **çevrimdışı model çalışması**. Gazebo ve uçuş yok. Buradaki her sayı modelden veya t06 loglarından türetilmiş bir **[HESAP]** değeridir; robot üzerinde ölçüm değildir. t06 değerleri `06_k_sweep/metrics.json` dosyasından alındı; orada ölçüm olarak duruyorlar ve burada **[ÖLÇÜM: t06]** etiketiyle anılıyor.

- **Kod:** `noc/opt/form_a.py` (acados OCP), `condensed_a.py` (numpy H, g), `preview_a.py`, `xi_assumption.py`, `run_07a.py`. Testler: `noc/tests/test_form_a.py`.
- **Config:** `noc/config/07a_form_a_offline.json`, seed 0. **Tekrar üretme:** `.venv/bin/python -m noc.opt.run_07a`.
- **Çıktılar:** `noc/results/07a_form_a_offline/metrics.json`, `preview.png`, `preview_sims.npz`.
- **Kod sürümü:** git `5dce07a` (çalıştırıldığı commit; raporla aynı commit'te bu dosyalar eklendi).
- **acados:** dc6668f853, acados_template 0.5.1, casadi 3.7.2; Python 3.12.3.

## Model ve varsayımlar

| Öğe | Değer | Tür |
|---|---|---|
| Kuvvet öngörüsü | F = K_x ξ, ξ = x_d − x (gövde, pom); t06 C2 5/5 seviyede ≤ 7.3 % | model; doğrulama [ÖLÇÜM: t06] |
| Durum, girdi | x = (K, T), u = ΔK; K⁺ = K + u, T⁺ = T − ½ ξ̄² u; DISCRETE | model |
| Stage parametreleri | ξ̄_k, F_ref,k, b | – |
| **Varsayım: ξ̄_k = ξ₀ (horizon boyunca sabit)** | ξ₀ = o adımda ölçülen ξ. Gerçekte ξ K ile düşüyor (t06: K = 4 → 12 için 0.1817 → 0.1665 m; pitch 3.3° → 8.2°). Hata aşağıda | VARSAYIM |
| K_v | karar değişkeni değil: K_v = 2ζ√(m K_önceki), ζ = 0.7, m = 2.72 kg (t06 ScheduledK). Bu yüzden sönüm kutusu yok | kural |
| Rijit temas, v = 0 | tank dolmaz: T_k = T₀ − ½ Σ ξ̄_i² u_i ≥ T_min | model |
| Maliyet | Σ_(k=1..N) q (ξ̄_k K_k + b − F_ref,k)² + R (K_k − K_ref)² + Σ_(k=0..N−1) S u_k²; q = 100.0, R = 0.01, S = 1.0, K_ref = 5.0 N/m (K̄_p) | seçim |
| Ufuk | N = 20, Δt = 0.05 s (1.0 s); SQP_RTI, PARTIAL_CONDENSING_HPIPM | config |
| Rampa | \|u\| ≤ r Δt = 2.0 × 0.05 = 0.100 N/m (t06 ile aynı r) | kısıt |
| Yanal kuvvet | ξ̄_k K_k ≤ r_xy = 5.0 N (uavpos komutu; b içermez). ξ = 0.18 m'de K ≤ 27.78 N/m | kısıt |
| Tank | T_k ≥ T_min = 0.01 J | kısıt |
| Soft seçeneği | `soft=True`: yanal kuvvet ve tank slack ile (L1 + L2 ceza `rho_l1`, `rho_l2`); varsayılan sert | seçenek |
| Offset-free | `offset_free=True`: b = F_ölçülen − ξ₀ K₀, horizon boyunca sabit. Kaynak `f_source` = `wo` (varsayılan, F = −efx) veya `ft` (yalnız doğrulama) | seçenek |

**K aralığı.** Alt sınır **K_min = 4 N/m**: t06'da uçulup C2 ile doğrulanan en düşük seviye (L1, +7.3 %) [ÖLÇÜM: t06]. Altı denenmedi; ayrıca temas kuvveti (K ξ ≈ 0.73 N, ξ = 0.18 m) ve serbest uçuşta konum sertliği (ω_n = √(K/m) = 1.21 rad/s, K = 4) küçülür [HESAP]. Üst sınırı yanal kuvvet kısıtı verir: K ≤ r_xy/ξ (27.8 N/m, ξ = 0.18 m) [HESAP]. Kutu üst sınırı 100.0 N/m yalnız sayısal, hiç aktif değil. **Uyarı:** doğrulanmış aralık 4–12 N/m; 12 N/m üstü modelin uzantısıdır.

## Birim testleri (`noc/tests/test_form_a.py`)

| Test | Sonuç [HESAP] | Ölçüt |
|---|---|---|
| H simetrik, pozitif tanımlı (N = 20, ξ = 0.18) | max \|H − Hᵀ\| = 0.0e+00; λ_min = 3.635, λ_max = 1109.6 (koşul 305) | λ_min > 0 |
| Kısıtsız: −H⁻¹g = acados | max \|Δu\| = 7.2e-15, aktif kısıt 0 | ≤ 1e-6 |
| Kısıtlar aktif: FULL_CONDENSING_QPOASES = PARTIAL_CONDENSING_HPIPM (3 elle kurulmuş + 20 rastgele örnek, seed 0; 23/23 örnekte aktif kısıt: K_min, du_max, du_min, lateral, tank) | max \|Δu\| = 3.3e-09; tüm status 0: True | ≤ 1e-6 |
| N = 1: K* = clip(−g/h, K_lo, K_hi) (6 durum: kırpmasız, K_min, rampa, yanal, tank) | max \|K_acados − K_clip\| = 3.3e-10 | ≤ 1e-6 |

Testler ayrıca KKT sertifikası (NNLS çarpanları, QP çözücüsüz), soft seçeneği (sert problem olursuz iken soft çözüyor) ve offset-free b'yi kontrol ediyor.

## Önizleme senaryosu

ξ = 0.18 m sabit; F_ref t = 2.0 s'de 1.0 → 1.8 N; K₀ = MPC'nin F0'daki kalıcı değeri (q ξ F0 + R K_ref)/(q ξ² + R) = 5.554 N/m (F0/ξ = 5.556), T₀ = 0.2 J; 6.0 s, Δt = 0.05 s adımlı kapalı döngü (her adım u₀ uygulanır). Önizlemeli: F_ref(t + jΔt); önizlemesiz: yalnız F_ref(t). [HESAP]

![önizleme](07a_form_a_offline/preview.png)

| | Önizlemeli | Önizlemesiz |
|---|---|---|
| Kuvvet takip RMSE, 0–6.0 s [N] | **0.1578** | **0.2848** |
| RMSE basamaktan önce / sonra [N] | 0.1007 / 0.1794 | 0.0003 / 0.3481 |
| K'nın ilk değiştiği an [s] | **1.15** | 2.05 |
| t = 2.0 s'de K [N/m] | 7.160 | 5.554 |
| F, F1'in 10 mN içine girdiği an [s] | 3.40 | 4.20 |
| Rampa sınırında geçen adım | 43 | 44 |
| Son K / F | 9.985 N/m / 1.7972 N | 9.985 N/m / 1.7972 N |
| En düşük T [J] (T_min 0.01) | 0.1282 | 0.1282 |

- **Rampa nedeniyle tek adımda yetişemez [HESAP]:** gereken ΔK (kalıcı değerler arası) = 9.985 − 5.554 = **4.431 N/m**; adım başına en fazla 0.100 N/m → **44.3 adım (≥ 45 adım = 2.25 s)**. Ufuk 1.0 s olduğundan önizleme basamağı en çok 1 s önceden görür; önizlemeli çözüm K'yı basamaktan önce artırıp hatayı basamağın iki yanına dağıtıyor.
- Önizleme RMSE'yi 0.2848 → 0.1578 N düşürüyor (44.6 %) [HESAP]. Bedeli basamaktan önce oluşan hata (RMSE önce 0.1007 N).
- R (K − K_ref)² çekişi kalıcı K'yı hedefin biraz altında tutuyor (son F 1.7972 N, hedef 1.8 N) [HESAP].
- **Offset-free (aynı senaryo, tesis F = ξK + (-0.1) N):** son 1 s ortalama hata b'siz -0.1028 N, b ile -0.0031 N [HESAP]. F_ölçülen burada tesisin kuvveti (WO yerine); WO'nun kendi ofseti (06_diagnosis §4) bu hesaba girmez.

## ξ-sabit varsayımının hatası (t06 verisiyle)

Seviye i'de ölçülen ξ_i ile seviye j için öngörü F̂ = K_j ξ_i. Komşu seviyeler arası ΔK = 2 N/m = r · N · Δt: varsayılan ayarlarla bir ufkun planlayabileceği en büyük K değişimi; bu yüzden komşu çiftler ufuk içi hatanın üst sınırı.

| Seviye | K [N/m] | ξ [m] [ÖLÇÜM: t06 pom] | F [N] [ÖLÇÜM: t06 F/T] |
|---|---|---|---|
| L1 | 4 | 0.1817 | 0.780 |
| L2 | 6 | 0.1792 | 1.079 |
| L3 | 8 | 0.1731 | 1.368 |
| L4 | 10 | 0.1678 | 1.663 |
| L5 | 12 | 0.1665 | 1.971 |

| ξ alınan → öngörülen | ΔK | F̂ = K_j ξ_i [N] | varsayım hatası K_j(ξ_i − ξ_j) [N] (%) | toplam F̂ − F_j [N] (%) | model hatası K_j ξ_j − F_j [N] (%) |
|---|---|---|---|---|---|
| L1 → L2 | +2 | 1.090 | +0.0150 (+1.40) | +0.0116 (+1.08) | -0.0034 (-0.31) |
| L2 → L3 | +2 | 1.434 | +0.0486 (+3.51) | +0.0653 (+4.77) | +0.0167 (+1.22) |
| L3 → L4 | +2 | 1.731 | +0.0529 (+3.15) | +0.0681 (+4.09) | +0.0152 (+0.91) |
| L4 → L5 | +2 | 2.014 | +0.0155 (+0.77) | +0.0429 (+2.18) | +0.0275 (+1.39) |
| L2 → L1 | -2 | 0.717 | -0.0100 (-1.38) | -0.0634 (-8.13) | -0.0534 (-6.85) |
| L3 → L2 | -2 | 1.039 | -0.0365 (-3.39) | -0.0398 (-3.69) | -0.0034 (-0.31) |
| L4 → L3 | -2 | 1.343 | -0.0423 (-3.06) | -0.0257 (-1.88) | +0.0167 (+1.22) |
| L5 → L4 | -2 | 1.665 | -0.0129 (-0.77) | +0.0023 (+0.14) | +0.0152 (+0.91) |
| L1 → L5 | +8 | 2.180 | +0.1819 (+9.10) | +0.2094 (+10.62) | +0.0275 (+1.39) |
| L5 → L1 | -8 | 0.666 | -0.0606 (-8.34) | -0.1141 (-14.62) | -0.0534 (-6.85) |

- Komşu çiftlerde (bir ufuk) varsayım hatası en çok **0.0529 N, 3.51 %** (ortalama 2.18 %) [HESAP]. K artarken ξ düştüğü için öngörü kuvveti fazla tahmin ediyor (pozitif hata).
- Tüm aralıkta (L1 ↔ L5, ΔK = 8 N/m, dört ufuk) hata +9.10 % / -8.34 % [HESAP]; her adımda ξ₀ yeniden ölçüldüğü için kapalı döngüde birikmez.
- Karşılaştırma: F = Kξ modelinin kendi hatası (ξ doğru seviyede) −1.4 … +7.3 % (t06 C2) [ÖLÇÜM: t06 / HESAP]. Ufuk içi varsayım hatası bundan küçük.
- Kontrol: ξ(K) doğrusal uyum eğimi -2.08 mm/(N/m), kesişim 0.1904 m [HESAP]; MPC kullanmıyor.

## Çözüm süreleri

Aynı problem (t = 1.5 s önizleme adımı, rampa ufkun bir kısmında aktif) 50 kez çözüldü; ısınma çözümü sayılmadı. `time_tot` acados'un kendi süresi, `wall` Python çağrısı dahil. Bu makinede, tek çekirdek, ölçülen süreler [ÖLÇÜM: bu bilgisayar].

| Çözücü | time_tot medyan / p95 [ms] | wall medyan / p95 [ms] | QP iter medyan | p95 wall / 20 ms |
|---|---|---|---|---|
| PARTIAL_CONDENSING_HPIPM | 0.334 / 0.801 | 0.338 / 0.814 | 5 | 4.1 % |
| FULL_CONDENSING_QPOASES | 0.146 / 0.172 | 0.148 / 0.176 | 20 | 0.9 % |

- Kapalı döngü önizleme koşusunda (HPIPM, 120 çözüm) wall medyan 0.464 ms, p95 1.491 ms, en çok 1.508 ms [ÖLÇÜM: bu bilgisayar].
- Kontrol periyodu 20 ms (50 Hz döngü); MPC adımı Δt = 50 ms. İki çözücü de periyodun çok altında. Döngüde genomix okuma/yazmaları (t05: medyan ~10 ms) bu sürelere eklenecek.

## Sınırlamalar

- Tesis modeli MPC modeliyle aynı (F = ξK, rijit, v = 0); sonuçlar modelin içindeki davranışı gösterir, Gazebo doğrulaması değildir.
- ξ sabit (0.18 m) alındı; gerçek ξ(K) düşüşü önizleme senaryosuna eklenmedi, hatası ayrı bölümde t06 verisiyle hesaplandı.
- T₀ = 0.2 J bir varsayım; tankın temas anındaki gerçek değeri henüz ölçülmedi. Bu senaryoda tank aktif değil.
- Ağırlıklar (q, R, S) veriyle ayarlanmadı (config `weights_note`).
