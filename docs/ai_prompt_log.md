# Claude Code istem kaydı

KON 447E Data Driven Control Systems, İTÜ
ELM-Based Adaptive PI Speed Control of a PMSM Drive: Comparison with a Fixed-Gain PI Controller
Araç: Claude Code (Anthropic)

Bu kayıt, Claude Code'a verilen görev promptunun (`KON447E_Claude_Code_Prompt.md`) istek istek dökümüdür. Her madde promptun bir bölümüne karşılık gelir; "Kaynak" satırı o bölümü gösterir. Claude Code bu istekler doğrultusunda MATLAB kodunu, LaTeX taslağını ve README'yi yazdı ya da düzenledi. Tarih ve kişi alanlarını ekip dolduracak. Bir istek ayrı bir oturumda değil de ana promptun içinde verildiyse tarih olarak ana promptun tarihi yazılmalı.

## Aşama 1: Envanter ve kapsam

### 1. Proje klasörünün envanteri
Kaynak: §1, §8.1 · Tarih: ____ · Kim: ____
> Proje klasörüne bak, önce git status'u kontrol et. Hangi MATLAB dosyaları çalışıyor, hangileri boş, Word taslağında hangi bölümler bitmiş, hangileri boş, liste çıkar. İlk incelemede hiçbir dosyayı taşıma ya da yeniden adlandırma.

### 2. Word şablonunun incelenmesi
Kaynak: §1 · Tarih: ____ · Kim: ____
> docs içindeki KON_447E_Term_Project_Report_Template_2.docx dosyasını oku. Başlıkları, Appendix A–C'deki denklem ve tabloları, üretici görsellerinin hangi iddiayı desteklediğini çıkar. DOCX'i değiştirme.

### 3. Onaylı kapsam
Kaynak: §1 · Tarih: ____ · Kim: ____
> Hocanın onayladığı kapsam şu: enkoder geri beslemeli FOC ile PMSM hız takibi, aynı FOC altında sabit PI ile ELM tabanlı adaptif PI karşılaştırması, one-step ve free-run doğrulama, yük basamağı, atalet değişimi, gürültü ve fiziksel rotor animasyonu. ELM'den sadece ∂ω(k+1)/∂iq_ref(k) duyarlılığını alıyoruz, o da dış hız PI kazançlarını güncellemek için. Bunun dışına çıkma.

### 4. Kod tarzı ve sınırlar
Kaynak: §1 · Tarih: ____ · Kim: ____
> MATLAB kodu öğrenci projesi gibi kısa ve okunur olsun. Class, framework, Simulink ya da hazır toolbox bloğu kullanma. RK4, PI, ELM, normalizasyon ve adaptasyon hesapları .m dosyalarında açıkça görünsün. Commit veya push yapma, değişiklikler yerelde kalsın.

## Aşama 2: Model ve sabit PI

### 5. Motor parametreleri
Kaynak: §3.2 · Tarih: ____ · Kim: ____
> model/params_pmsm.m'deki değerleri 255-CZI48-100 datasheet'iyle karşılaştır (p = 4, J = 0.004057 kg·m², Vdc = 48 V, n_rated = 3300 rpm). Datasheet'ten gelen, türetilen ve tahmin edilen değerleri ayır. Rs, Ld, Lq ve B bizim tahminimiz, raporda üretici değeri gibi geçmesin.

### 6. Mekanik ve elektriksel büyüklükler
Kaynak: §3.1 · Tarih: ____ · Kim: ____
> Durum vektörü [id iq omega_m theta_m]. Bir yerde mekanik ve elektriksel hız karışmış olabilir. omega_e = p*omega_m ve theta_e = p*theta_m kullanımını bütün dosyalarda kontrol et. İç hesaplar rad/s, grafikler rpm.

### 7. Gerilim sınırı kontrolü
Kaynak: §3.2 · Tarih: ____ · Kim: ____
> Senaryoları seçmeden önce kararlı durumda dq gerilim vektörünün Vmax = Vdc/sqrt(3) altında kaldığını kontrol et. Hangi hız ve akımda sınıra geldiğimizi CSV'ye yaz. Her hızda tepe tork alabildiğimizi varsayma.

### 8. Örnekleme zamanları
Kaynak: §3.3 · Tarih: ____ · Kim: ____
> Ts = 100 µs, hız döngüsü her 10 adımda bir, yani 1 ms. Komutların ne zaman tutulup ne zaman güncellendiği kodda belli olsun. PWM ve anahtarlama simüle edilmiyor, raporda da simüle edilmiş gibi yazılmasın. id_ref = 0, alan zayıflatma yok.

### 9. Akım PI'ları
Kaynak: §3.4 · Tarih: ____ · Kim: ____
> control/current_pi.m'yi tamamla: dq akım PI'ları, basit çapraz bağ giderme, gerekirse back-EMF ileri besleme. Gerilim limitini sqrt(vd^2 + vq^2) <= Vmax olarak ortak vektöre uygula. İşaretleri pmsm_dq.m ile karşılaştır.

### 10. Anti-windup ve kayıtlar
Kaynak: §3.4 · Tarih: ____ · Kim: ____
> İki döngüye de basit bir anti-windup koy ve hangi kuralı seçtiğini yaz. Ham komut, sınırlanmış komut, gerçek akım ve limit bayrakları ayrı ayrı kaydedilsin. Simüle edilen akımı sayısal olarak kırpıp ihlal metriğini sıfır gösterme.

### 11. Sabit hız PI ayarı
Kaynak: §3.5 · Tarih: ____ · Kim: ____
> Sabit hız PI'sini Kt/(J s) üzerinden bant genişliği ya da kutup yerleştirme ile ayarla. İç döngü dıştan belirgin şekilde hızlı olsun. Hesabı kısaca göster, sonra nominal senaryoda dene.

### 12. Sıfır öğrenme oranı kontrolü
Kaynak: §3.5 · Tarih: ____ · Kim: ____
> Adaptif mod öğrenme oranları sıfırken sabit PI ile birebir aynı çıktıyı vermeli. Bunu test et, fark çıkarsa sebebini bul.

### 13. Gürültü senaryosu
Kaynak: §3.6 · Tarih: ____ · Kim: ____
> Gürültü sadece ölçülen hıza eklensin, dağılımı ve standart sapması belli olsun. İki kontrolcü aynı örnekleme anlarında aynı gürültü dizisini görsün. omega_true ve omega_meas ayrı tutulsun, metrikler gerçek hızdan hesaplansın.

## Aşama 3: Veri ve ELM

### 14. Tanılama verisi
Kaynak: §4.1 · Tarih: ____ · Kim: ____
> main_step2_data.m: sabit PI çalışırken farklı hız referansları ve sınırlı PRBS ya da basamaklı iq uyarımı ile veri topla. Kaydedilen iq_ref limitten geçmiş, uygulanan değer olsun. Eğitim, doğrulama ve test koşuları farklı hız ve yük profilleriyle olsun, tohumları ve profil sürelerini kaydet.

### 15. Regresör seçimi
Kaynak: §4.2 · Tarih: ____ · Kim: ____
> Regresör olarak omega(k), omega(k-1), iq_ref(k), iq_ref(k-1) ile başlayalım. Hedef omega(k+1) mi deltaOmega mı, doğrulama sonucuna göre basit olanı seç. J, yük momenti gibi kontrolcünün bilmediği büyüklükler girdi olmasın.

### 16. Normalizasyon
Kaynak: §4.3 · Tarih: ____ · Kim: ____
> Normalizasyonu sadece eğitim verisinden öğren, doğrulama ve teste aynı dönüşümü uygula. Gecikmeli örnekleri koşu sınırlarının üstünden birbirine bağlama.

### 17. ELM eğitimi
Kaynak: §4.3 · Tarih: ____ · Kim: ____
> elm_train.m: tanh aktivasyon, sabit tohumla rastgele giriş ağırlıkları ve sapmalar, çıkış ağırlıkları ridge en küçük kareler ile. inv() kullanma. Birkaç nöron sayısı ve ridge değeri dene, seçimi doğrulamaya göre yap, teste en son bak. Seçim tablosu CSV olarak kalsın.

### 18. One-step ve free-run
Kaynak: §4.4 · Tarih: ____ · Kim: ____
> eval_prediction.m'de one-step ile free-run'ı ayır. Free-run'da tahminler hız yuvalarına geri beslensin, arada gerçek hızla sıfırlama olmasın. Test yörüngelerinde gerçek, one-step ve free-run hızı aynı zaman ekseninde çiz. Aynı testte persistence ile de karşılaştır.

### 19. Analitik Jacobian
Kaynak: §4.5 · Tarih: ____ · Kim: ____
> elm_jacobian.m: G = (sigma_y/sigma_u) * beta' * ((1-h.^2).*W(:,iu)), birimi (rad/s)/A. iu'nun gerçekten iq_ref(k) yuvası olduğunu kontrol et. Fark hedefi kullanılırsa omega(k) sabit tutulsun.

### 20. Jacobian kontrolü
Kaynak: §4.5 · Tarih: ____ · Kim: ____
> Analitik Jacobian'ı birkaç eğitim ve doğrulama noktasında merkezi farkla karşılaştır. Mümkünse modeli aynı başlangıçtan iki kez, küçük bir iq_ref farkıyla çalıştırıp işarete ve yaklaşık büyüklüğe de bak. Sonuçlar jacobian_check.csv'ye yazılsın.

## Aşama 4: Adaptasyon ve deneyler

### 21. Kazanç güncelleme yasası
Kaynak: §5.1 · Tarih: ____ · Kim: ____
> adaptive_gains.m: L = 0.5*e_next^2, güncelleme yönü +[eta_p; eta_i] .* (e_next*G*[e; z_used]). omega_meas(k+1) gelmeden güncelleme yapılmasın. İntegral durumunun güncellemeden önce mi sonra mı kullanıldığını koda yorum olarak yaz.

### 22. Sınırlar ve dondurma kuralı
Kaynak: §5.2 · Tarih: ____ · Kim: ____
> Öğrenme oranlarını küçük ve ayrı seç. Örnek başına değişim limiti ve nominal kazanç çevresinde alt-üst sınır koy. Doygunlukta, Jacobian geçersizken ya da eğitim aralığı dışındayken güncellemeyi beklet ve nedenini her örnekte logla. Ayarları doğrulama koşularında belirle, testten önce dondur.

### 23. Senaryo seti
Kaynak: §5.3 · Tarih: ____ · Kim: ____
> scenarios.m: nominal takip, sabit hızda yük basamağı, nominalden farklı atalet, ölçüm gürültüsü ve eğitimde olmayan bir hız referansı. İki kontrolcü her koşuda aynı başlangıcı, referansı, yükü ve gürültüyü görsün. Yük N·m, atalet kg·m² ya da çarpan, gürültü std ve birimiyle tabloda olsun.

### 24. Metrikler
Kaynak: §5.4 · Tarih: ____ · Kim: ____
> compute_metrics.m: gerçek hızdan RMSE, IAE, overshoot, toparlanma süresi. Efor için ∫iq_ref² dt, birimi A²·s. Komut kırpma süresi, akım limitini aşma süresi ve maksimum aşım ayrı kolonlarda olsun. Adaptifin kötü kaldığı senaryolar da tabloda görünsün.

### 25. Beklenmeyen sonuç olursa
Kaynak: §5.5 · Tarih: ____ · Kim: ____
> Adaptif PI bir senaryoda beklenenden kötü çıkarsa modeli değiştirmeden önce sırayla bak: referans erişilebilir mi, birim dönüşümü, integratör şişmesi, Jacobian yuvası, eğitim aralığı, güncelleme indeksi. Sonuç iyi çıksın diye senaryoyu sonradan değiştirme.

## Aşama 5: Figürler ve animasyon

### 26. Figür kuralları
Kaynak: §6 · Tarih: ____ · Kim: ____
> Bütün grafikler MATLAB'da üretilsin, Python ya da dış çizim sitesi yok. PNG'ler exportgraphics ile 300 dpi, results/figures altında. Sabit ve adaptif renkleri her grafikte aynı tut.

### 27. Gerekli grafikler
Kaynak: §6 · Tarih: ____ · Kim: ____
> En az şunlar olsun: tahmin doğrulama, hız karşılaştırması, iq_ref ile gerçek iq, yük etkisi, Kp ve Ki'nin zamanla değişimi. Yakınlaştırmayı sadece yorumladığımız olayı göstermek için kullan.

### 28. Dosya yolları
Kaynak: §6 · Tarih: ____ · Kim: ____
> Yolları mfilename('fullpath') ve fullfile ile kur, bizim bilgisayara özgü mutlak yol olmasın. Klasör yoksa oluşturulsun.

### 29. Rotor animasyonu
Kaynak: §6 · Tarih: ____ · Kim: ____
> viz/animate_pmsm.m: stator, rotor ve şafta bağlı bir işaret theta_m ile dönsün. Yanında zaman, hız, referans, yük, iq komutu ve anlık Kp, Ki aynı zaman indeksinden güncellensin. Sabit ve adaptif yan yana olsun. Zor olursa tek rotor ve iki hız eğrisi yeter.

### 30. Aliasing ve kayıt
Kaynak: §6 · Tarih: ____ · Kim: ____
> 3300 rpm'de video kare hızında rotor geri dönüyormuş gibi görünebilir, aliasing'i kontrol et. Yavaşlatma kullanırsan oranı ve gerçek simülasyon zamanını ekrana yaz. MP4'ü VideoWriter ile kaydet, rapordaki PNG kareler de aynı fonksiyondan çıksın.

### 31. Görsel eşleşme tablosu
Kaynak: §6 · Tarih: ____ · Kim: ____
> README'ye her görsel için çıktı yolu, çalıştırılacak betik, kullanılan MAT dosyası ve üreten fonksiyon tablosu ekle. Kayıtlı MAT'tan sadece figür üretmek için hangi komutun çalıştırılacağını da yaz.

### 32. Temiz test çalıştırması
Kaynak: §6 · Tarih: ____ · Kim: ____
> Test ederken mevcut sonuçlarımızı silme, ayrı bir geçici çıktı klasörü kullan. Varsayılan çıktı yolunu değiştirme.

## Aşama 6: Rapor, sunum, README

### 33. LaTeX report structure
Kaynak: §7 · Tarih: ____ · Kim: ____
> Write the LaTeX report in English, following the headings of the Word template: preface, problem, theory, data preparation, implementation, simulation, animation, discussion, conclusion, individual contributions, references, appendices. Leave student numbers and contribution fields as visible placeholders.

### 34. Fixed ELM vs. OS-ELM in the text
Kaynak: §2 · Tarih: ____ · Kim: ____
> The Word draft says the ELM updates its own weights online. Our main experiment keeps the ELM fixed and adapts only the PI gains. Fix the method and scope text in the .tex and describe these as two separate mechanisms. Leave the Word file as it is.

### 35. Report style pass
Kaynak: §1 · Tarih: ____ · Kim: ____
> Go over the report text with Wikipedia's "Signs of AI writing" page in mind. Remove generic claims, promotional words, filler transitions, repeated conclusion paragraphs and vague attributions. Each conclusion sentence should name the scenario, the number and the unit. Keep our own wording where it's fine.

### 36. Sonuç tabloları
Kaynak: §7 · Tarih: ____ · Kim: ____
> Rapordaki sonuç tabloları MATLAB çıktısından gelsin, write_report_tables ile .tex tablo dosyası üret. Eksik sonuç varsa yerine tahmini sayı koyma.

### 37. Kaynakça
Kaynak: §7 · Tarih: ____ · Kim: ____
> Denklemlerin kaynaklarını ve references.bib'deki bibliyografik bilgileri kontrol et. Datasheet linkini Word'deki Appendix C'den al, içeriği teyit edemediysen bunu belirt.

### 38. Sunum
Kaynak: §7 · Tarih: ____ · Kim: ____
> 15 dakikalık sunum hazırla: problem, teori, yöntem, uygulama, bulgular, animasyon, sonuç, bireysel katkılar. Görseller MATLAB PNG'lerinden ve animasyon dosyasından gelsin. Sabit bir konuşmacı sırasına bağlı olmasın, her birimiz her slaytı anlatabilmeli.

### 39. README ve katkı tablosu
Kaynak: §7 · Tarih: ____ · Kim: ____
> README'de MATLAB sürümü, bağımlılıklar, çalışma sırası, LaTeX derleme komutu ve teslim listesi olsun. Katkı tablosunda doğrulanmamış görev ataması yapma, o kısmı biz dolduracağız.

## Aşama 7: Çalıştırma ve kapanış

### 40. Tam çalıştırma
Kaynak: §8.7 · Tarih: ____ · Kim: ____
> MATLAB'ı bul, sürümünü kaydet, proje kökünden run_all'ı çalıştır. Hata çıkarsa düzelt ve o adımı tekrar çalıştır. Çalışmayan bir şeyi çalışmış gibi raporlama, sayı veya figür uydurma.

### 41. Son özet
Kaynak: §8.8 · Tarih: ____ · Kim: ____
> Sonda kısa bir özet yaz: hangi dosyaları korudun, hangilerini ekledin, her şeyi hangi komutlar yeniden üretiyor, hangi testler gerçekten koştu, açık kalan doğrulamalar neler.
