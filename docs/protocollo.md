# Protocollo del Revo Metro Y Pro (ricavato dal traffico del proprio scanner)

Scanner: lighttpd su 192.168.179.1 (rete Wi-Fi propria). Comandi `GET /cgi-bin/zx_cmd.cgi?...`, stream `GET /cgi-bin/zx_media.cgi?camera_id=33&type_id=20`
(linee laser: JPEG 1600x2400, sinistra sopra, destra sotto; intestazione fotogramma `44 33 22 11` + lunghezza uint32 LE).

Registri del preprocessore (`system_cmd=echo s <reg> <valore> >/dev/rk_preisp`):

| registro | significato (dedotto) | valori visti |
|---|---|---|
| 0x03001 | modalita' di scansione | 7 Cross Lines, 11 Parallel Lines, 9 Single Line |
| 0xb07 | luminosita' (tabella brightnessGainMap) | Normale 26-30, Scuro 2-3, Lucido 6 |
| 0x903 | guadagno x 0x10 | 0x10 (1), 0x20 (2, Scuro) |
| 0x911 | esposizione/tempo laser (?) | Normale 200, Scuro 1000, Lucido 800 |
| 0xb08 | parametro per modalita'/oggetto (?) | Cross 217, Parallel 245, Single 60, Scuro 801, Lucido 397 |
| 0x910 | sempre 16000 in scansione | |
| 0xb04 | proiezione laser: 0 spenta, 1 accesa. La modalita' (0x03001) si cambia solo a laser spento | 0/1 |
| 0x701 | 1 spegne il laser (provato) | 1 |

Tabelle dello scanner (`/data/brightnessGainMap.json`): lineGeneral, lineDark, lineReflect, surface = coppie (luminosita', guadagno).
Fonte: cattura Wireshark del 05/11/2026 (scan 1-9 di scan_log.md). Nessun file di Revo Metro decifrato.

## Cambio di modalita' (catture del 06/11/2026, cap_b e cap_c, captures_win2/)
Revo Metro manda `0x03001 <codice>` (7 Cross, 11 Parallel, 9 Single) anche a laser acceso: i fotogrammi
cambiano 0,3 s dopo. Poi, dopo mezzo secondo: `0xb01 1, 0x910 16000, 0x911 200, 0x903 0x10, 0xb07 30, 0x48d 255,
0xb08 <217|245|60>, 0x707 200 400, 0x903 0x10, 0xb04 1, 0xb07 26, 0xb04 0`, e `0xb04 1` dopo 0,45 s.
Lo scanner ricorda la modalita' tra una scansione e l'altra. Un secondo `0x03001` mandato pochi secondi dopo
il primo (all'avvio dello stream) viene ignorato: la modalita' va messa direttamente nella sequenza di avvio.

Full Field (luce strutturata): stream `zx_media.cgi?camera_id=21`, `set_display_type=6` 800x600,
`set_depth_output_fmt=3`; registri `0x904 0, 0x702 800 600 (_1/_2), 0x481 1, 0x4010 0x1006 0, 0x488 0,
0x705 5, 0xa05 1, 0xa04 0, 0xb07 12`.
Fotogrammi (07/11/2026): compressi QuickLZ 1.5 livello 1 (intestazione 0x47, 9 byte: flag, dimensione compressa,
dimensione decompressa). Decompressi 2.880.000 byte: profondita' 800x600 uint16 in centesimi di mm (camera sinistra
rettificata, coincide con la nostra stereo entro 0,03 mm), poi 4 immagini IR 800x600 8 bit: 0 e 1 senza motivo
(sinistra, destra), 2 e 3 col motivo. Profondita' solo tra 200 e 400 mm (0x707 200 400). Proiettore acceso ~4 s dopo,
3-8 fotogrammi al secondo. Esposizione 0x911 3000 come Revo satura le superfici chiare: 1000.
