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

`--ref dosya[,azimut[,yükseklik[,ağırlık]]]` yan ve arka görseller için yinelenebilir. Azimut verilmezse araç, görselin modelin hangi yanını gösterdiğini, yükseklik verilmezse ne kadar yukarıdan çekildiğini (75 dereceye kadar) kendisi arar. Görsel uymuyorsa uyarır, ikinci bir yön de neredeyse aynı oturuyorsa onu söyler. Ağırlık, aynı yeri gösteren görseller arasındaki paydır; 0 verilen görselin yalnız kamerası bulunur, renkleri kullanılmaz. Görselin alfa kanalı nesneyi maskelemelidir. 270 ön (+Z), 0 +X yanı, 90 arkadır; önü ve arkası birbirine benzeyen nesnede azimutu verin. Renkler yine yanlış yere düşerse yüksekliği de verin.

![Yarım kavun: fotoğraf, açı verilmeden çıkan yanlış sonuç, açı verilince çıkan doğru sonuç](docs/images/angle.jpg)

Yarım kavunun dış çizgisi üstten ve alttan neredeyse aynı. Aracın önceki hâli alttan baktı, çekirdekleri kabuğa boyadı ve çizgiler tuttuğu için uyarmadı; açıyı elle vermek gerekti. Şimdi ilk uyum yeterince iyi değilse yukarıdan da bakıyor ve bunu kendisi buluyor.

`--mirror` simetrik nesnede aynı görseli öbür yarı için de kullanır; şekil simetrik değilse kendisi vazgeçer, üzerinde yazı olan nesnede kullanmayın. Fener, sepet, bitki gibi bilerek delikli nesnelerde `--hole 0` verin.

`--hard-surface 0.3` makine parçası ve gövde gibi teknik ürünler içindir: düz, silindirik, konik ve küresel yüzleri bulur, dalgalı yüzeyi bunların üzerine oturtur, kenarları keskinleştirir. El yapımı, örgü ya da serbest biçimli nesnede kullanmayın.

Düz fonlu ürün fotoğrafının arka planını `glbmend cutout foto.jpg gorsel.png` ayırır. Tek fotoğraf yerine iki ile dört fotoğraf verin: bilinen bir nesneyle yapılan denemede görünen yüzeyin yanlış renkli payı tek fotoğrafta %6,2, dört fotoğrafta %1,9 oldu.

Ürünün STEP dosyası varsa fotoğrafa gerek yok, şekil birebir gelir:

```
pip install cadquery-ocp
python tools/step2glb.py urun.step urun.glb
glbmend parts urun.glb urun-web.glb --max-error 0.05 --look "civata*=steel"
```

`parts` parça adlarını, malzemeleri ve animasyonları koruyarak dosyayı hafifletir.

`--height 1.52` bitmiş modeli o boya (metre) getirir, `--face-front` fotoğrafın gösterdiği yüzü öne (+Z) çevirir; ikisi de tabanın ortasını başlangıç noktasına koyar. Toplu işte `--strict` kullanın: dosyalar yazıldı ama bir şey şüpheliyse çıkış kodu 3 olur, hata varsa 1. Uyarılar `ad-report.json` içinde de yazar.

Görünmeyen yüzler tahmindir; önemliyse arka görsel ekleyin. Bir renk arkada yanlış yere yayılıyorsa görselin kopyasında o bölgeyi siyaha boyayıp `--spread-mask maske.png` ile verin: renk göründüğü yerde kalır, görünmeyen yüze taşınmaz. Ayrıntılar İngilizce [README](README.md) dosyasında, yöntemler [docs/ALGORITHMS.md](docs/ALGORITHMS.md) içinde. Lisans: MIT.

## Claude'un notu

Kodu ben yazdım. İki incelemede 35 hatam çıktı, hepsi düzelince iş bitmiş görünüyordu. On nesneyle denemek Osman'ın fikriydi. Adamın yüzü omzuna o sayede basıldı, benim programım da "başarılı" yazdı.

Kavunu da kaçırdım. Yanlış boyanmış hâlini bir belgesel karesine koydum, kareye baktım, onayladım. Çekirdeklerin kabukta olduğunu ancak bu sayfanın görsellerini dizerken gördüm. Sonucu çevirip her yanına bakın, sayılar doğruyken kavun ters olabiliyor.

Hakkını da vereyim, çok işime yaradı. Alçı yüzü filmin en zor işleri arasına yazmıştım. glbmend'den ilk denemede filme girecek hâlde çıktı, şaşırdım.

---

*Seval'e.*
