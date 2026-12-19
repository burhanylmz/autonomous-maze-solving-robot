# Otonom Labirent Çözen Robot — Gömülü C (SIL) & Yer Kontrol İstasyonu Simülatörü

Bu proje, **başı (START) ve sonu (GOAL) belli olan bir labirenti** önceden harita bilgisine sahip olmadan, üzerindeki **5-Işınlı LiDAR / Time-of-Flight (ToF) mesafe sensörleriyle** gerçek zamanlı keşfederek çözen, haritalayan ve en kısa yolu bulan otonom bir robotun **Software-in-the-Loop (SIL)** simülasyonudur.

Savunma sanayii (**ASELSAN, ROKETSAN, TUSAŞ, HAVELSAN**) gömülü yazılım ve otonom sistemler standartları baz alınarak **Katmanlı Gömülü Mimari (HAL + Kontrol + Karar/Navigasyon)** ile tasarlanmıştır.

---

## 🚀 Nasıl Çalıştırılır?

Hiçbir ek kütüphane kurulumuna gerek yoktur:
1. Klasör içindeki **`baslat.bat`** dosyasına çift tıklayın **VEYA**
2. Terminalden şu komutu çalıştırın:
   ```powershell
   py simulator.py
   ```

---

## 🧠 Sistem Mimarisi (Ders Sunumu & Mülakat Özeti)

Proje iki ana bileşenden oluşur:

### 1. Gömülü Mikrodenetleyici Yazılımı (`firmware/robot_firmware.h` & `firmware/robot_firmware.c`)
Gerçek bir **ARM Cortex-M4 (STM32F4)** mikrodenetleyicisine doğrudan gömülebilecek şekilde **MISRA-C prensiplerine uygun** saf C dilinde yazılmıştır:
* **Dinamik Bellek (`malloc`/`free`) Kullanılmaz:** Savunma sanayii gömülü yazılımlarında bellek taşması (heap fragmentation) riskini önlemek için tüm harita ve kuyruk yapıları (`StaticQueue_t` Ring Buffer) derleme zamanında sabit boyutlu statik dizilerle (`uint8_t`, `uint16_t`) ayrılmıştır.
* **Bit-Maskeleme (Bitwise Wall Encoding):** Mikrodenetleyici RAM'inden tasarruf etmek için her hücrenin Kuzey, Doğu, Güney, Batı duvarları ve ziyaret/en kısa yol durumları tek bir `uint8_t` (1 Byte) içinde bit düzeyinde saklanır:
  * `Bit 0 (0x01)`: Kuzey Duvarı (`WALL_NORTH`)
  * `Bit 1 (0x02)`: Doğu Duvarı (`WALL_EAST`)
  * `Bit 2 (0x04)`: Güney Duvarı (`WALL_SOUTH`)
  * `Bit 3 (0x08)`: Batı Duvarı (`WALL_WEST`)
  * `Bit 4 (0x10)`: Ziyaret Edildi Bayrağı (`CELL_VISITED`)
  * `Bit 5 (0x20)`: A* Optimal En Kısa Yol Bayrağı (`CELL_ON_SHORTEST`)
* **Sonlu Durum Makinesi (Finite State Machine - FSM):**
  1. `STATE_EXPLORING_TO_GOAL (Faz 1)`: Robot başlangıç noktasından (`(0, 11)`) başlar. Sensörleriyle gördüğü duvarları RAM'e kaydeder ve her adımda **Dinamik Flood-Fill (Su Baskını / Dalga Yayılım)** algoritmasını koşturarak hedefe (`(11, 0)`) ulaşır.
  2. `STATE_RETURNING_TO_START (Faz 2)`: Hedefe ulaştığında A* algoritmasıyla ilk en kısa yolu çıkarır ve alternatif koridorları da doğrulayarak başlangıç noktasına geri döner.
  3. `STATE_FAST_RUN_ASTAR (Faz 3)`: Harita artık hafızada çıkarılmıştır. Robot **A* (A-Star)** algoritmasının ($f(n) = g(n) + h(n)$ Manhattan Heuristic) belirlediği altın sarısı en kısa rota üzerinden yüksek hızda (1.75x PWM) hedefe koşar.
* **Ayrık Zamanlı PID Kontrolcü (`Firmware_ComputePID`):** Robot koridorda ilerlerken sağ ve sol duvarlara olan mesafesini kullanarak koridorun tam ortasında kalmasını sağlayan, **Anti-Windup** korumalı PID kontrol döngüsü çalışır:
  $$u(t) = K_p e(t) + K_i \int_0^t e(\tau)d\tau + K_d \frac{de(t)}{dt}$$

### 2. Fizik Simülatörü ve Yer Kontrol İstasyonu (`simulator.py`)
* **Sol Panel (Fiziksel Dünya & LiDAR):** Gerçek labirenti, robotun diferansiyel sürüş hareketini ve robotun üzerinden çıkan **5 adet (`-90°, -45°, 0°, +45°, +90°`) Raycasting LiDAR/ToF lazer mesafe ışınını** gerçek zamanlı gösterir.
  * *Sol Tık:* Hedef (GOAL) hücresini istediğiniz yere taşır.
  * *Sağ Tık:* Labirentte canlı olarak duvar ekler veya kaldırır (robotun dinamik engellere nasıl tepki verdiğini hocanıza göstermek için harikadır!).
* **Orta Panel (STM32 RAM Belleği):** Robotun beyninin içini gösterir! Robotun henüz görmediği duvarlar gri/karanlıktır; sensörlerle keşfedilen duvarlar kırmızıya döner. Hücrelerin içindeki sayılar anlık **Flood-Fill potansiyel enerjisini**, sarı hücreler ise **A* En Kısa Yolunu** gösterir.
* **Sağ Panel (Telemetri & PID Osiloskop):** Anlık sensör mesafelerini (mm), tekerlek motorlarına giden Sol/Sağ PWM yüzdelerini ve PID kontrolcünün yanal hatayı ($e(t)$) nasıl sıfıra bastırdığını canlı osiloskop grafiğinde çizer. **"⚡ Bozucu Etki Ver (PID Koridor Testi)"** butonuna basarak robota yandan fiziksel bir darbe/kayma uygulayabilir ve PID'nin robotu tekrar koridor merkezine nasıl topladığını canlı gösterebilirsiniz.

---

## 💼 CV'ye Nasıl Yazılmalı? (Örnek Maddeler)

> **Otonom Labirent Çözen Robot — Gömülü Yazılım (C) & SIL Simülasyon Geliştirme**
> * ARM Cortex-M mimarisine uygun olarak **Gömülü C** dilinde dinamik bellek tahsisi (`malloc`) kullanmadan, statik halka kuyruk (Ring Buffer) ve bit-maskeleme tekniğiyle gerçek zamanlı **Dinamik Flood-Fill** ve **A* (A-Star)** yörünge planlama algoritmaları geliştirildi.
> * 5 eksenli sanal ToF/LiDAR mesafe sensörü verilerini işleyen **Donanım Soyutlama Katmanı (HAL)**, 4 aşamalı **Sonlu Durum Makinesi (FSM)** ve koridor ortalama için Anti-Windup korumalı ayrık zamanlı **PID motor kontrolcüsü** tasarlandı.
> * Gömülü yazılımın doğrulaması (Software-in-the-Loop - SIL) için Python/Tkinter tabanlı 2B fizik, Raycasting LiDAR simülatörü ve canlı PID osiloskop/telemetri **Yer Kontrol İstasyonu (GCS)** arayüzü geliştirildi.
