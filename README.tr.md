# glbmend (çalışma adı)

Görselden 3B üreten modellerin ham çıktısını işlemcide temiz, dokulu bir GLB'ye çevirir. Yalnız serbest lisanslı kod kullanır; ekran kartı gerekmez.

Yaptıkları: yüzeyi onarır ve kapatır, referans görselin kamerasını bulur, rengi yansıtır, görünmeyen yerleri malzeme malzeme tamamlar, üçgen sayısını düşürür, UV açar, doku pişirir, küçük bir sahne işler.

```
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
glbmend finish ham.glb cikti/ad --ref on.png,270 --lod 150000,2048
```

`--ref dosya,azimut[,yükseklik[,ağırlık]]` yan ve arka görseller için yinelenebilir. Ağırlık, aynı yeri gösteren görseller arasındaki paydır; 0 verilen görselin yalnız kamerası bulunur, renkleri kullanılmaz. Görselin alfa kanalı nesneyi maskelemelidir. 270 ön (+Z), 0 +X yanı, 90 arkadır. Görsel nesneye yukarıdan bakıyorsa yüksekliği de verin.

Görünmeyen yüzler tahmindir; önemliyse arka görsel ekleyin. Ayrıntılar İngilizce [README](README.md) dosyasında, yöntemler [docs/ALGORITHMS.md](docs/ALGORITHMS.md) içinde. Lisans: MIT.
