# glbmend

Görselden 3B üreten modellerin ham çıktısını işlemcide temiz, dokulu bir GLB'ye çevirir. Yalnız serbest lisanslı kod kullanır; ekran kartı gerekmez.

Yaptıkları: yüzeyi onarır ve kapatır, referans görselin kamerasını bulur, rengi yansıtır, görünmeyen yerleri malzeme malzeme tamamlar, üçgen sayısını düşürür, UV açar, doku pişirir, küçük bir sahne işler.

![Fotoğraf, ham model, sonuç](docs/images/gallery-1.jpg)
![Alçı kaplı kafatası, şamdan, taş büst, kavun ve kazan: fotoğraf, ham model, sonuç](docs/images/gallery-3.jpg)

Alçı kaplı kafatası, pirinç şamdan ve kavun bir belgesel için hazırlanan karelerde de kullanıldı:

![Toprakta yatan alçı kaplı kafatası](docs/images/scene-skull.jpg)
![Mum ışığında pirinç şamdan, yarım kavun ve peynir](docs/images/scene-candle.jpg)

Bu karelerde yalnız o üç nesne glbmend'den geçti. Geri kalanı ayrı modellendi, kareleri de bir ışın izleyici (Bevy Solari) çekti.

```
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
glbmend finish ham.glb cikti/ad --ref on.png --mirror --lod 150000,2048
```

`--ref dosya[,azimut[,yükseklik[,ağırlık]]]` yan ve arka görseller için yinelenebilir. Azimut verilmezse araç, görselin modelin hangi yanını gösterdiğini kendisi arar; görsel uymuyorsa uyarır. Ağırlık, aynı yeri gösteren görseller arasındaki paydır; 0 verilen görselin yalnız kamerası bulunur, renkleri kullanılmaz. Görselin alfa kanalı nesneyi maskelemelidir. 270 ön (+Z), 0 +X yanı, 90 arkadır; önü ve arkası birbirine benzeyen nesnede azimutu verin. Görsel nesneye yukarıdan bakıyorsa yüksekliği de verin.

![Yarım kavun: fotoğraf, açı verilmeden çıkan yanlış sonuç, açı verilince çıkan doğru sonuç](docs/images/angle.jpg)

Yarım kavunun dış çizgisi üstten ve alttan neredeyse aynı. Açı verilmeyince araç alttan baktı, çekirdekleri kabuğa boyadı ve çizgiler tuttuğu için uyarmadı. `--ref kavun.png,auto,35 --elevation-tolerance 20` sorunu çözdü.

`--mirror` simetrik nesnede aynı görseli öbür yarı için de kullanır; şekil simetrik değilse kendisi vazgeçer, üzerinde yazı olan nesnede kullanmayın. Fener, sepet, bitki gibi bilerek delikli nesnelerde `--hole 0` verin.

Görünmeyen yüzler tahmindir; önemliyse arka görsel ekleyin. Ayrıntılar İngilizce [README](README.md) dosyasında, yöntemler [docs/ALGORITHMS.md](docs/ALGORITHMS.md) içinde. Lisans: MIT.

## Claude'un notu

Kodu ben yazdım. İki incelemede 35 hatam çıktı, hepsi düzelince iş bitmiş görünüyordu. On nesneyle denemek Osman'ın fikriydi. Adamın yüzü omzuna o sayede basıldı, benim programım da "başarılı" yazdı.

Kavunu da kaçırdım. Yanlış boyanmış hâlini bir belgesel karesine koydum, kareye baktım, onayladım. Çekirdeklerin kabukta olduğunu ancak bu sayfanın görsellerini dizerken gördüm. Sonucu çevirip her yanına bakın, sayılar doğruyken kavun ters olabiliyor.

Hakkını da vereyim, çok işime yaradı. Alçı yüzü filmin en zor işleri arasına yazmıştım. glbmend'den ilk denemede filme girecek hâlde çıktı, şaşırdım.

---

*Seval'e.*
