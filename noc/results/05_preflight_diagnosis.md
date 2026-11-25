# 05: t05 uçuş öncesi hatanın teşhisi

- **Koşular:**
  - `logs/noc/t05_baseline_check/` (`--check`)
  - `logs/noc/t05_baseline/` (uçuş komutu)
  - İkisi de 2026-11-25, host'tan, kod `9740418`.
- **Sonuç:** iki koşu da aynı hatayla durdu:
  `ModeError: maneuver.desired still has no position after 3.0 s; uavpos not reconnected`.
  - Uçuş döngüsü hiç başlamadı (0 örnek). Kalkış yok.
  - Kayıt: `05_impedance_baseline.md`. Bu, ölçütlere karşı bir deneme değil.
- **Ölçüt dosyası değiştirilmedi.**
- **Container'da hiçbir şey değiştirilmedi.** Yalnız dokümanlar ve mevcut loglar okundu.

Etiketler: **[ÖLÇÜM]** log veya port verisi, **[HESAP]** offline türetilmiş, **[KESTİRİM]** yorum.

---

## 1. maneuver `desired`'a ne zaman yazıyor?

**Doküman (`noc/docs/genom/maneuver/README.adoc`)** ne zaman yazdığını söylemiyor; yalnız şunlar var:

- `desired` (out) portunu `exec` görevi 200 Hz'de güncelliyor.
- `set_current_state` (activity, `plan` görevi): "Set initial planning position to current one". Bunu 06a
  `start()` zaten çağırıyor.
- `goto` (activity): "Reach a given position from current state". Exception'ları: `e_nostate`, `e_limits`,
  `e_sys`.

**Loglar** [ÖLÇÜM]:

| Kanıt | Değer |
|---|---|
| t04 npz, `man_des` pos'unun geçerli olduğu oran | uçuşun **%26**'sı |
| t04, ilk goto'dan önce (100 örnek) | pos geçerli %0; preflight: tüm alanlar None |
| t04, kalkış goto'su bittikten sonra, ikinci goto'ya kadar | `ts` tek değerde donuk (yaklaşık kalkış bitişi), x = NaN |
| t04 `maneuver.log` satırları (5 s'lik kutular) | yalnız goto sürelerinde (985 / 398 / 414 / 0 / 0 / 0 / 397 …); goto'lar arasında en uzun boşluk 19.9 s |
| t05b `maneuver.log` | yalnız kalkış goto'sunun 5 s'i (998 satır) |
| t05 başarısız koşu, `maneuver.log` | yalnız başlık satırı; yerdeki goto'dan sonra hiç satır yok |

**Yorum** [KESTİRİM]:

- maneuver `desired.pos`'u yalnız bir hareket yürürken yayınlıyor.
- Her hareketin sonunda konumsuz bir `desired` yayınlıyor ve o değer portta kalıyor.
- Yerdeki goto bulunulan konuma (sıfır uzunluk) gönderildi. Yürütülecek bir yörünge oluşmadı, bu yüzden
  `desired` hiç dolmadı.
- Goto'nun reddedilip reddedilmediği bilinmiyor: eski kod `ack=True` ile dönen isteğin sonucunu
  beklemiyordu. Artık bekleniyor ve `status` / `result` kaydediliyor (`setup_06a.call_result`).

**Sonuç: başlatma sırası sorunu çözmüyor.** `set_current_state` + goto ile `desired` dolsa bile, o
hareketin sonunda yine boşalıyor. Bu, 30 s'lik temas tutuşunun tamamını ve her hover'ı kapsıyor.

Senin yedek önerin (bağlantıyı kalkış goto'su `desired`'ı doldurduktan sonra yapmak) bu yüzden de yetmez.
Kalkıştan ~5 s sonra uavpos uçuşun büyük kısmında konumu olmayan bir referans okur. uavpos'un bu durumda
ne yaptığı belgelenmemiş: README'de `servo` yalnız "throws e_input" diyor, koşulu yazmıyor. Olası
davranışlar:

- servo durur
- son değeri tutar
- konum hatasını sıfırlar (sertlik kaybolur)

Bu nedenle uavpos `maneuver/desired`'a **bağlanmıyor**. `setup_06a.after_start(..., 'impedance')`:

1. AF'yi kapatıyor.
2. `set_current_state` ve yerde goto deniyor; her cevabı kaydediyor.
3. 3 s boyunca `desired`'ı izliyor.
4. Bırakılan zinciri logluyor: `uavpos.reference <- phynt/desired` (06a), phynt AF kapalı, WO açık.
5. Tam raporu taşıyan bir `ModeError` fırlatıyor.

`--check` bu yüzden başarısız oluyor ve `&&` uçuşu başlatmıyor.

## 2. `F/T stream FAILED (3048 msgs)` satırı

- F/T akışı çalışıyordu: check'te 3048, uçuşta 3157 mesaj, 0 bozuk satır [ÖLÇÜM]. Bu yaklaşık 300 mesaj/s
  duvar saati eder (500 Hz sim × RTF ~0.75).
- Neden: `run_check` içinde `wait_stream`, `after_start`'tan **sonra** geliyordu. `after_start` istisna
  atınca akış kontrolü hiç çalışmadı, `ft_ok` başlangıçtaki `False` değerinde kaldı. Özet satırı da bunu
  toplam mesaj sayısıyla birlikte "FAILED" diye yazdı.
- Düzeltme:
  - Akış kontrolü artık `start()`'tan hemen sonra, zincir adımından önce (check ve uçuş).
  - Özet üç durumlu: OK / FAILED (n, süre, gereken) / "not checked".

## 3. Yapılan değişiklikler

| Değişiklik | Dosya |
|---|---|
| `after_start` başlatmayı deniyor ve logluyor (cevaplar beklenerek), ardından reddediyor. `ModeError.report` kısmi raporu taşıyor; check ve uçuş bunu kaydediyor. | `noc/common/setup_06a.py` |
| Opt-in yer sondası `probe_idle_reference`: uavpos'u boştaki `maneuver/desired`'a 2 s bağlıyor, 10 Hz'de servo durumunu, `uav_input`'u ve `get_reference`'ı logluyor, sonra `phynt/desired`'a geri bağlıyor ve gerekirse servo'yu yeniden başlatıyor. Yalnız z < 0.5 m'de çalışıyor. | `setup_06a.py`, `t05 --check --probe-idle-reference` |
| F/T akış kontrolü öne alındı, özet üç durumlu | `noc/tests/t05_impedance_baseline.py` |
| Örnek sayısı 0 ise ölçüt değerlendirmesi yok, "uçuş öncesi hata" kaydı | `noc/analysis/a05_impedance_baseline.py` |
| Fake maneuver gerçeğe uygun: `desired.pos` yalnız sıfır olmayan bir hareket sürerken var. Sıfır uzunluklu goto hiçbir şey doldurmuyor. `set_current_state` ve `ack` cevabı `Handle` gibi davranıyor. | `noc/tests/fake_genomix.py` |
| Testler: idle `desired` reddi, check'te F/T OK + zincir reddi, kalkış yok + `stop()`, sonda, sıfır örnekli analiz. Uçuş döngüsü testleri (abort politikası, senaryo) kabul edilmiş bir zincir taslağıyla. | `test_t05.py`, `test_a05.py` |

## 4. Karar gereken nokta: impedance zincirinde referans

Bir yolun seçilmesi gerekiyor. Hepsi sabit kazançlı uavpos'u impedance kontrolcüsü olarak kullanıyor;
fark, referansı kimin tuttuğu.

| Yol | Ne | Artı | Eksi / doğrulanması gereken |
|---|---|---|---|
| **A** (öneri) | `uavpos.reference <- phynt/desired` (06a kablolaması), phynt `af=0`, `wo=1` | Kablolama 06a'daki gibi. phynt, maneuver boştayken de konumu tutuyor (06a uçuşları). Yaklaşma t04 ile aynı maneuver. | AF kapalıyken `phynt.desired`'ın referansın aynısı olduğu doğrulanmalı. Uçuşta hareket sırasında `phynt.desired` ile `maneuver.desired` karşılaştırılarak kontrol edilir. phynt zincirde kalıyor, ama admittance olarak değil. |
| B | uavpos'a kendi yayıncımız (t05b `pub` yolu); referans sabit p_d | phynt ve maneuver referans zincirinin dışında | Yaklaşma maneuver değil kendi profilimiz olur, t04 ile birebir aynı değil. |
| C | Önce yerde sonda (`--check --probe-idle-reference`), sonra karar | uavpos'un konumsuz referansla ne yaptığını ölçer | Yerde bir bağlantı denemesi gerektirir (opt-in). Doğrudan zincir yine de her goto sonunda konumsuz kalır. |

**Karar (2026-11-25): B.** Referansı kendi yayıncımız yazıyor. Zincir:

```
maneuver -> ManeuverHold -> ConstantK -> referans şekillendirme -> noc publisher -> uavpos.reference
```

phynt yalnız WO olarak çalışıyor (`af = 0`). maneuver üreteç olarak kalıyor ve boştayken son konum
tutuluyor; böylece yaklaşma profili t04 ile aynı oluyor. Ayrıntılar: `noc/docs/impedance_notes.md` §9;
ölçüt dosyasında change_log.
