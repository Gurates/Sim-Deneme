# RSim2

**Yapay zekânın kontrol edebildiği masaüstü robot kol simülatörü.** Robot kolunu içe aktar, Claude, Codex veya başka bir MCP istemcisini bağla ve bir nesneyi almasını iste. Hareket doğru görünüyorsa gerçek servolara gönder.

[English](README.md) · [MCP kılavuzu (İngilizce)](docs/mcp.md) · [Katkı (İngilizce)](CONTRIBUTING.md) · [Değişiklikler (İngilizce)](CHANGELOG.md)

![RSim2'de kutu tutan bir SO-101 robot kolu](docs/images/rsim2.png)

> RSim2 geliştirmenin erken aşamasında. Eksikler ve uyumluluğu bozan değişiklikler olabilir.

## Özellikler

- **MCP ile yapay zekâ kontrolü.** Sahneyi okumak, hareket planlamak ve nesne tutmak için 22 araç; örneğin `get_scene_summary`, `move_tcp`, `grasp_object` ve `place_object`.
- **Dahili yapay zekâ paneli.** Kendi Google Gemini veya OpenAI API anahtarınla çalışır.
- **Fizik.** NVIDIA PhysX ile yer çekimi, sürtünme ve temasla tutma.
- **Robot içe aktarma.** STL ve OBJ modelli URDF ve MJCF (`.urdf`, `.xml`).
- **Hareket.** Kesintisiz veya parça parça oynatma, dosyaya kaydetme ve dosyadan yükleme.
- **Çarpışma denetimi.** Robotun kendisiyle, zeminle ve nesnelerle çarpışması; istenen çiftler yok sayılabilir.
- **Sim2Real.** PWM servoların StandardFirmata ile, doğrudan veya PCA9685 kartıyla canlı kontrolü. Hareketi Arduino kodu, Arduino başlık dosyası veya Raspberry Pi Python betiği olarak dışa aktarma.

## Başlangıç

[JDK 21](https://adoptium.net/temurin/releases/?version=21) ve OpenGL 3.3 destekli bir ekran kartı gerekir.

```sh
git clone https://github.com/Gurates/Sim-Deneme.git RSim2
cd RSim2
```

Windows:

```powershell
.\gradlew.bat :app:run
```

Linux ve macOS:

```sh
./gradlew :app:run
```

RSim2, Windows 11'de geliştirilip test ediliyor. Linux ve macOS kütüphaneleri derlemede var, ama henüz kimse denemedi. Denersen sonucu bildirmen işe yarar.

### İlk adımlar

1. **Import Robot**'a tıkla, bir `.urdf` veya MJCF `.xml` dosyası seç. RSim2 projeyi aynı klasöre `robot.json` adıyla kaydeder ve **aynı adlı dosya varsa üzerine yazar**.
2. **Import Object** ile sahneye OBJ veya STL model ekle.
3. **MCP** veya **AI**'a tıkla ve robota ne yapacağını söyle.

Elinde robot modeli yoksa, görseldeki [SO-101](https://github.com/TheRobotStudio/SO-ARM100) açık kaynaktır.

### Kontroller

| Girdi | İşlev |
|---|---|
| Sol veya sağ tuşla sürükleme | Etrafa bakma |
| Sağ tuş + W A S D | Hareket |
| Sağ tuş + Boşluk / Sol Shift | Yukarı / aşağı |
| Tekerlek | Yakınlaşma |
| Sol tık | Seçme |
| Ctrl+Z, Ctrl+Y | Geri alma, yineleme |
| Delete | Seçileni silme |

## Yapay zekâ istemcisini bağlama

1. **MCP**'ye, sonra **Enable MCP**'ye tıkla.
2. İstemcinin biçimini seç ve **Copy Configuration**'a tıkla.
3. Metni istemcinin MCP ayarlarına yapıştır ve yeniden bağlan.

Sonra şunu dene: *"Küpü al ve tepsinin üstüne koy."*

Kopyalanan HTTP ayarında erişim anahtarı var, commit etme. Araç listesi ve ipuçları [MCP kılavuzunda](docs/mcp.md).

## Gerçek donanım

> [!WARNING]
> Gerçek servolar aniden ve kuvvetli hareket edebilir. Her hareketi önce simülasyonda dene, kolun çevresini boş tut ve servo gücünü elle kesebileceğinden emin ol. Yazılımdaki acil durdurma, donanımdakinin yerini tutmaz: servolar son hedeflerinde kalabilir.

1. Karta StandardFirmata (57600 baud) yükle.
2. Inspector'da servo pinlerini veya PCA9685 kanallarını ata.
3. **Sim2Real**'ı aç, porta bağlan ve **Start Live Sync**'e tıkla.

MCP hareketleri yalnızca simülasyonda çalışır, canlı eşitleme açıkken reddedilir.

## Bilinen sınırlar

- Kaydedilen projeler robotun ayrı çarpışma şekillerini saklamaz. Yeniden açılan projede tutma daha az güvenilirdir, bu yüzden robot dosyasını yeniden içe aktar.
- Kaydedilen projeler sahnedeki nesneleri içermez.
- Yapay zekâ hareket planlarken pencere yaklaşık bir saniyeye kadar donabilir.
- DAE modelleri yüklenmez. RSim2 aynı adlı bir STL veya OBJ dosyası arar.
- Yapay zekâ paneli API anahtarlarını `ai_config.json` dosyasında düz metin olarak saklar. Git bu dosyayı yok sayar; dosyayı paylaşma.

## Katkı

Hata bildirimleri, denediğin robotlar ve pull request'ler işe yarar. Bkz. [CONTRIBUTING.md](CONTRIBUTING.md).

## Lisans

[Apache License 2.0](LICENSE). Üçüncü taraf bileşenler [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) dosyasında.
