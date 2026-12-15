# Compressione dei fotogrammi Full Field

Descrizione del formato con cui lo scanner comprime i fotogrammi Full Field (camera 21), scritta il 21/11/2026 come
base per il decompressore `src/MetroYPro.Core/Qlz.cs`. Il formato e' quello di QuickLZ 1.5, livello 1: qui e' descritto
con parole nostre e il decompressore e' scritto da questa descrizione, senza codice di QuickLZ.

## Intestazione

Il primo byte contiene dei flag:

| bit | significato |
|---|---|
| 0 | 1 = dati compressi, 0 = dati copiati cosi' come sono |
| 1 | 1 = intestazione lunga (9 byte), 0 = corta (3 byte) |
| 2-3 | livello di compressione (01 = livello 1, l'unico che lo scanner usa) |
| 6 | sempre 1 |

I fotogrammi dello scanner cominciano con 0x47: compressi, intestazione lunga, livello 1.

- Intestazione lunga: byte 1-4 = lunghezza dei dati compressi intestazione compresa, byte 5-8 = lunghezza dei dati
  decompressi; interi a 32 bit little-endian.
- Intestazione corta: byte 1 = lunghezza compressa, byte 2 = lunghezza decompressa.

Se i dati non sono compressi, dopo l'intestazione ci sono i byte decompressi cosi' come sono.

## Corpo

Il corpo e' una successione di elementi, ognuno o un byte letterale o un rimando a byte gia' scritti. Quale dei due
lo dice una parola di controllo:

- La parola di controllo e' un intero a 32 bit little-endian, letto dai dati. Il bit 31 fa da sentinella: i bit da 0 a
  30 si consumano uno per elemento, dal meno significativo; quando restano solo la sentinella (valore 1), si legge la
  parola successiva. Una parola appena letta si tratta come se avesse il bit 31 sempre a 1.
- Bit a 0: un byte letterale, che si copia dall'ingresso all'uscita.
- Bit a 1: un rimando.

### Rimandi

Il livello 1 non scrive la distanza del rimando: scrive un'impronta di 12 bit dei 3 byte da copiare, e chi decomprime
tiene una tabella da 4096 posizioni, aggiornata via via che scrive l'uscita, con l'ultima posizione vista per ogni
impronta.

- Si leggono 2 byte come intero little-endian (16 bit). I 12 bit alti sono l'impronta, i 4 bassi la lunghezza.
- Se i 4 bit bassi non sono zero, la lunghezza del rimando e' quel valore piu' 2 (da 3 a 17 byte) e il rimando occupa
  2 byte.
- Se sono zero, la lunghezza e' il terzo byte (da 18 in su) e il rimando occupa 3 byte.
- La sorgente e' la posizione che la tabella ha per quell'impronta. I byte si copiano uno alla volta in avanti: sorgente
  e destinazione si possono sovrapporre (ripetizioni).

### Impronta e tabella

- Impronta di una posizione p dell'uscita: si leggono i 3 byte p, p+1, p+2 come intero little-endian a 24 bit (v), e
  l'impronta e' (v XOR (v >> 12)) AND 0xFFF.
- La tabella parte con tutte le posizioni a 0.
- Si tiene l'ultima posizione gia' inserita (all'inizio: nessuna). Dopo ogni elemento si inseriscono nella tabella,
  in ordine, le posizioni nuove che hanno gia' i loro 3 byte scritti:
  - dopo un rimando lungo L che finisce in d (prima posizione libera): tutte quelle fino a d - L (l'inizio del rimando);
    poi l'ultima inserita diventa d - 1, cioe' le posizioni dentro il rimando NON entrano nella tabella;
  - dopo dei letterali che finiscono in d: tutte quelle fino a d - 3.

### Fine

Gli ultimi 10 byte dell'uscita (o tutti, se l'uscita e' piu' corta) sono sempre letterali: arrivati li', si copiano i
byte restanti uno alla volta, consumando comunque un bit della parola di controllo per ciascuno (e leggendo la parola
successiva quando serve), senza piu' aggiornare la tabella.

## Verifica

Il decompressore va provato su tutte le registrazioni Full Field: ogni fotogramma deve dare esattamente 2.880.000 byte
(profondita' 800x600 a 16 bit e 4 immagini 800x600) e consumare esattamente la lunghezza dichiarata nell'intestazione.
