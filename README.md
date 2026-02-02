# Multistatik Akustik Sualtı Hedef Takibi (EKF)

Bu proje, iki boyutlu bir su altı gözetleme ortamında pasif sensörler (sonoboylar) ve bir sonar
kaynak (helikopter) kullanarak doğrusal ve sabit hızla hareket eden bir denizaltının takip edilmesini
ele alır. Ölçüm geometrisinin doğrusal olmaması nedeniyle hedef takibi için Genişletilmiş Kalman
Filtresi (Extended Kalman Filter - EKF) tasarlanmıştır. MATLAB ortamında gerçekleştirilen
simülasyonlar ve Monte Carlo analizleri, algoritmanın gürültülü ölçümler altında dahi kararlı bir
şekilde hedef konumunu kestirebildiğini göstermektedir.

## Yöntem

- Hedef hareketi: Doğrusal, sabit hızlı dinamik model
- Ölçüm modeli: TDOA (Varış Zamanı Farkı) ölçümleri
- Kestirim: Genişletilmiş Kalman Filtresi (EKF)

## Gereksinimler

- MATLAB (script ve grafik desteği olan bir sürüm)

## Çalıştırma

MATLAB içinde aşağıdaki komutu çalıştırın:

```
main
```

`main.m` dosyası tekil senaryo (görsel kontrol) ve Monte Carlo performans analizini üretir.

## Dosyalar

- `main.m`: Tüm simülasyon ve EKF takip kodu
- `Rapor.pdf`: Proje raporu
- `sonuclar/`: Simülasyon ve analiz çıktıları

## Sonuçlar

- `sonuclar/senaryo-a-yorunge-takibi.png`: Senaryo A yörünge takibi (gerçek ve EKF tahmin)
- `sonuclar/senaryo-a-anlik-konum-hatasi.png`: Senaryo A anlık konum hatası
- `sonuclar/monte-carlo-analizi.png`: Monte Carlo RMSE (N tekrar için zamanla değişim)
- `sonuclar/monte-carlo-analizi-sigma-0-05.png`: Ölçüm gürültüsü sigma=0.05 s için RMSE
- `sonuclar/monte-carlo-analizi-sigma-0-1.png`: Ölçüm gürültüsü sigma=0.1 s için RMSE

## Lisans

Bu depo MIT Lisansı ile sunulmaktadır. Ayrıntılar için `LICENSE` dosyasına bakın.
Türkçe çeviri (bağlayıcı olmayan): `LİSANS-ÇEVİRİ.md`.
