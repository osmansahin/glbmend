# glbmend

Görselden 3B üreten modellerin ham çıktısını işlemcide temiz, dokulu bir GLB'ye çevirir. Yalnız serbest lisanslı kod kullanır; ekran kartı gerekmez.

Yaptıkları: yüzeyi onarır ve kapatır, referans görselin kamerasını bulur, rengi yansıtır, görünmeyen yerleri malzeme malzeme tamamlar, üçgen sayısını düşürür, UV açar, doku pişirir, küçük bir sahne işler.

![Fotoğraf, ham model, sonuç](docs/images/gallery-1.jpg)

```
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
glbmend finish ham.glb cikti/ad --ref on.png --mirror --lod 150000,2048
```

`--ref dosya[,azimut[,yükseklik[,ağırlık]]]` yan ve arka görseller için yinelenebilir. Azimut verilmezse araç, görselin modelin hangi yanını gösterdiğini kendisi arar; görsel uymuyorsa uyarır. Ağırlık, aynı yeri gösteren görseller arasındaki paydır; 0 verilen görselin yalnız kamerası bulunur, renkleri kullanılmaz. Görselin alfa kanalı nesneyi maskelemelidir. 270 ön (+Z), 0 +X yanı, 90 arkadır; önü ve arkası birbirine benzeyen nesnede azimutu verin. Görsel nesneye yukarıdan bakıyorsa yüksekliği de verin.

`--mirror` simetrik nesnede aynı görseli öbür yarı için de kullanır; şekil simetrik değilse kendisi vazgeçer, üzerinde yazı olan nesnede kullanmayın. Fener, sepet, bitki gibi bilerek delikli nesnelerde `--hole 0` verin.

Görünmeyen yüzler tahmindir; önemliyse arka görsel ekleyin. Ayrıntılar İngilizce [README](README.md) dosyasında, yöntemler [docs/ALGORITHMS.md](docs/ALGORITHMS.md) içinde. Lisans: MIT.

---

*Seval'e.*
