# ttgo-pocsag

POCSAG/DAPNET-semafoon voor de **LilyGO TTGO T3 V1.6.1 (433 MHz, SX1278)**, met pieper, herinnering
voor ongelezen berichten en groeps-RIC's.

Dit is een aangepaste versie van [lora-pocsag](https://github.com/sq5nry/lora-pocsag) van SQ5NRY
(commit `bb667018bb5f8e0959375989b1b5a777d3d85fe3`), onder de MIT-licentie. De oorspronkelijke
uitleg staat in [README-lora-pocsag.md](README-lora-pocsag.md).

## Wat is er anders

- **Pieper:** bij een bericht voor jou 8 seconden lang vier korte piepjes per seconde.
- **Herinnering:** elke 5 minuten een kort piepje zolang er een ongelezen bericht is, ook na een herstart.
- **Teller:** het scherm toont hoeveel berichten er zijn ontvangen, van welke RIC ook. Zo zie je dat de
  ontvangst werkt. De teller begint na een druk op de knop en na een herstart weer bij 0.
- **Berichten:** een bericht voor je eigen RIC of een groeps-RIC komt in beeld. Meerdere ongelezen
  berichten komen om de 6 seconden een voor een voorbij, met de teller ertussen; lange berichten in
  delen. De laatste 10 blijven bewaard, ook na een herstart. Kort na het starten staan eerst de
  opstartregels (IP-adres, weblogin) in beeld.
- **Automatisch bijregelen:** aan het begin van elke uitzending meet de ontvanger hoeveel de frequentie
  afwijkt en regelt hij zichzelf bij, tot 6 kHz. De afwijking in Hz staat klein onder de teller. De laatste
  waarde blijft bewaard voor de volgende start. Zenden gebeurt altijd op de ingestelde frequentie.
- **Leesknop:** stopt het piepen, zet alle berichten op gelezen en zet de teller op 0.
- **Groeps-RIC's:** maximaal 8 extra RIC's die net zo werken als je eigen RIC.
- **Wifi:** een netwerk toevoegen of verwijderen wordt direct opgeslagen.

## Aansluiten

| Onderdeel | Pin | Aansluiting |
|---|---|---|
| Actieve 5V-pieper | IO13 | via 1 kOhm en een NPN-transistor (BC547 of 2N2222) |
| Leesknop | IO4 | drukknop naar GND |

```
5V ---------- (+) pieper (-) ---------- collector
IO13 -- 1 kOhm ------------------------ basis
GND ----------------------------------- emitter

IO4 --------- drukknop --------- GND
```

Zet bij een magnetische pieper een diode (1N4148) over de pieper, met de streep naar 5V.
Gebruik **niet IO26**: die pin zit aan DIO0 van de radiochip. IO13 hoort bij de SD-kaartsleuf, dus laat
die leeg.

## Bouwen

1. Arduino IDE of `arduino-cli` met het pakket **esp32 by Espressif** (getest met 3.3.12).
2. Bibliotheken: **RadioLib 7.8.1**, **U8g2** (2.36.19) en **NimBLE-Arduino** (2.6.1).
   RadioLib 8.0.0 werkt niet: de radio start dan niet en geeft `ERR radio init: -12`.
3. Bord **ESP32 PICO-D4**, partitieschema **Minimal SPIFFS (Large APPS with OTA)**.

```
arduino-cli lib install RadioLib@7.8.1 U8g2 NimBLE-Arduino
arduino-cli compile -b esp32:esp32:pico32:PartitionScheme=min_spiffs pocsag_fw
arduino-cli upload -p COM14 -b esp32:esp32:pico32:PartitionScheme=min_spiffs,UploadSpeed=230400 pocsag_fw
```

Vervang `COM14` door je eigen poort. Voer na een wijziging in `webui/pocsag_console.html` eerst
`python tools/make_web_page.py` uit.

## Instellen

Via de webpagina van het bord of de seriele poort (115200 baud):

| Commando | Wat het doet |
|---|---|
| `/ric N` | Eigen RIC |
| `/group add N`, `/group del N`, `/group clear` | Groeps-RIC's beheren (direct opgeslagen) |
| `/mon 0` of `/mon 1` | Op de webpagina alleen eigen berichten, of alles (de laatste 20 blijven bewaard) |
| `/test tekst` of `/test RIC:tekst` | Ontvangst van een bericht nabootsen, zendt niets uit |
| `/c Hz` | Frequentiecorrectie |
| `/afc`, `/afc 0`, `/afc 1` | Status van het automatisch bijregelen, uit, aan (direct opgeslagen) |
| `/wifi add NAAM\|WACHTWOORD` | Wifi toevoegen (direct opgeslagen) |
| `/read`, `/unread` | Alles op gelezen, status tonen |
| `/beep`, `/beep 2` | Alarm of herinneringspiepje testen |
| `/save` | Overige instellingen opslaan |

### Frequentie afregelen

De ontvangstfrequentie kan per bord flink afwijken. Bij het bord waarmee dit is getest was de correctie
ruim 6 kHz, en zonder die correctie kwam er geen enkel bericht door. Zet een ongemoduleerde draaggolf op
439.9875 MHz (ongeveer -70 dBm), kies een smal filter met `/bw 5.2`, volg de signaalsterkte met `/rssi 1`
en schuif met `/c` tot je midden tussen de twee filterflanken zit. Zet daarna het filter terug, bijvoorbeeld
met `/bw 12.5`, en sla op met `/save`. Zet het automatisch bijregelen tijdens het afregelen uit met `/afc 0`.

## Zenden

De firmware kan ook zenden. Daarvoor is op deze frequentie een zendmachtiging nodig. Zend nooit zonder antenne.

## Licentie

MIT, zie [LICENSE](LICENSE). Copyright van het oorspronkelijke project: Pawel Stobinski (SQ5NRY).