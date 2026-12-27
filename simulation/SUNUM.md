# Sunum akışı

## Başlamadan önce

1. `index.html` dosyasını Chrome'da aç. İnternet gerekmez. Dosyayı USB belleğe de kopyala.
2. F11 ile tam ekran yap. Yazılar projeksiyonda küçük kalırsa Ctrl ve + tuşlarıyla büyüt.
3. Sayfa açılınca simülasyon kendiliğinden çalışır. Birkaç saniye sonra kamyon gelir ve RV2 aramaya başlar. Yalnızca haritayı göstermek için H tuşuna bas, panelleri geri getirmek için yine H. RV2'yi fareyle tutup sinyalin kötü olduğu bir yere bırakabilirsin; ×20 hızda birkaç saniye içinde sinyal aramaya başlar.
4. Adım adım anlatım istersen "Sunumu başlat" düğmesine bas ve adımları bir kez baştan sona geç. İleri: sağ ok, geri: sol ok. Sunum kumandası da çalışır.
5. Okulun bilgisayarını kullanacaksan dosyayı USB'den masaüstüne kopyala ve sunumdan önce orada bir kez dene.

**Açılmazsa:** Sayfa "WebGL2" hatası verirse Chrome'u güncelle ya da Edge veya Firefox ile dene. Olmazsa kendi bilgisayarını projeksiyona bağla.

## Dokuz adım

| Adım | Ekranda | Söylenecek |
| --- | --- | --- |
| 1 | RV2 kapalı, mesaj ulaşmıyor | Binalar iki ekibin arasını kesiyor. LoRa bile doğrudan ulaşamıyor. |
| 2 | Mesaj EV1 → RV2 → EV3 gidiyor | Röle açılınca mesaj iki sıçramayla ulaşıyor, onayı da geri geliyor. |
| 3 | Sinyal haritası | Röle yeşil bölgede durmalı. Gerçek araç bu haritayı göremez, yalnızca kendi ölçümlerini bilir. |
| 4 | Kamyon park ediyor | Üç algoritma aynı anda aynı sorunla karşılaşıyor: sabit, rapordaki, uyarlanır. |
| 5 | 10 dakika sonrası | Bu haritada sabit röle zayıf kalıyor, hareket edenler düzeliyor. Bu tek bir örnek. |
| 6 | Fırtına | Yağmur bu frekansta sinyali neredeyse hiç etkilemiyor. Etki ıslak yaprak, ıslak anten ve kaygan zeminden geliyor. |
| 7 | Durdurma komutu | Operatör aracı durdurabiliyor, röle yine de mesaj taşıyor. |
| 8 | RV2'nin bataryası bitiyor | Araç önce hareketi kesiyor, kalan enerjiyle mesaj taşıyor. Batarya bitince röle kapanıyor ve iletişim kopuyor. Yaklaşık 15 saniye bekle. |
| 9 | Sonuçlar | Yol kapanınca hareket işe yarıyor. Yol açıkken gereksiz, o yüzden araç durmayı bilmeli. |

Tur bitince serbest gösterim: izleyicilerden birine mesaj yazdır, haritaya bina ya da kamyon koydur, aracı sürüklet.

## Sorulabilecek sorular

**Bu gerçek kod mu, animasyon mu?**
Araçların kararlarını, ESP32 için yazdığımız C kodu veriyor. Tarayıcıda aynı dosyalar çalışıyor. Radyo dalgaları, hava ve hareket ise modelleniyor.

**Kod ESP32'de denendi mi?**
Hayır. Bilgisayarda birim testlerinden ve sahte donanım testinden geçti. Parçalar gelince kartta denenecek.

**Hareketli röle her zaman daha mı iyi?**
Hayır. Şehirde yol açıkken sabit röle mesajların %99,7'sini, uyarlanır arama %99,2'sini ulaştırdı, yani hareket bir şey kazandırmadı. Kamyon park edince fark açıldı: %88,6 ve %94,5.

**Araç sürekli böyle dolaşacak mı?**
Hayır. Bağlantı en az 45 saniye zayıf kalmadan yola çıkmıyor. En çok üç arama yapıyor, ilk noktadan 30 metreden fazla uzaklaşmıyor. Sonra en iyi noktada park edip operatöre bildiriyor. 30 dakika sonra ya da ortam belirgin değişirse yeniden deniyor. Turuncu izli rapordaki algoritmada böyle bir sınır yok, o dolaşmaya devam ediyor.

**Aracı elle başka yere koyarsak ne olur?**
Bağlantı zayıfsa çevrede arar. Tamamen koptuysa son iyi yerine, engellerin etrafından dolaşarak döner. Gerçek araçta taşıdıktan sonra "devam et" komutu verilmeli, çünkü araç taşındığını kendisi anlamıyor. Denediğimiz 45 şehir noktasının (80 ve 150 m uzak) 43'ünde bağlantı düzeldi. EV1 ya da EV3 binaların arkasına taşınırsa çoğu zaman tek röle yetmiyor.

**Sürekli hareket ederse bataryası bitmez mi?**
Daha hızlı biter, bunu da hesapladık. Kamyonlu şehirde sabit röle 68, uyarlanır arama 66, rapordaki algoritma 50 saat dayandı. Motorlar tahminimizin üç katı akım çekerse 68, 63 ve 38 saat. Araç düşük bataryada hareketi kesiyor, yalnızca mesaj taşıyor. Motor akımı henüz ölçülmedi, bu yüzden saatler tahmin.

**Sonuçlara ne kadar güvenebiliriz?**
Algoritmaları karşılaştırmak için kullanıyoruz. Gerçek menzili tahmin etmiyor, çünkü model sahada ölçülmedi. Hangi değerlerin varsayım olduğu `MODEL.md` dosyasında yazıyor.

**%90 hedefi tuttu mu?**
Uyarlanır aramanın ortalaması üç sahada da %90'ın üstünde. Ama her tek denemede değil, bu yüzden "karşılandı" demiyoruz.

**Neden daha uzun menzil için SF12 kullanmıyorsunuz?**
Paketler havada yaklaşık iki kat uzun kalır ve %10 yayın sınırı daha çabuk dolar.

**Tasarımda ne değişti?**
Simülasyon bir hata gösterdi. Tekrar gönderilen paket aynı kimliği taşıdığı için RV2 onu kopya sanıp atıyordu. RV2 artık kimliği 3 saniye sonra unutuyor. İkinci sorun, aramanın hiç bitmemesiydi; uyarlanır aramaya durma kuralı ekledik.
