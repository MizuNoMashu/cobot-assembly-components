# Design: coda di operazioni e sessioni nel `RobotManager`

> **Stato:** bozza di design, **nessun codice implementato**.
> **Scopo:** sostituire il `409 robot occupato` con una **coda di operazioni** serializzata, gestendo più **sessioni** (client) senza inconsistenze.
> Ogni decisione ha uno stato: ✅ **Confermata** (scelta dell'utente), 🟡 **Proposta** (default consigliato, da confermare), ❓ **Aperta** (serve una risposta prima di implementare).

---

## 1. Contesto: com'è oggi

| Aspetto | Oggi |
|---|---|
| Concorrenza | un lock non bloccante (`_operation_lock`); se occupato → **409** |
| Thread | **un thread nuovo per operazione** (`run_async`), creato col `threading` originale (non quello patchato da eventlet) |
| Identità del client | **nessuna** |
| Ordine / storia | nessun ordine; solo `last_operation` |
| Significato del 202 | "l'operazione è **partita**" |
| Gripper | route **sincrone**, eseguite nel green thread della richiesta, fuori dal lock (tranne `/home`) |
| Controlli sullo stato | alcune route leggono lo stato del robot **dentro la richiesta HTTP** (es. limite del giunto 7 nello screw) |
| Stop / recovery | `POST /robot/stop` e `POST /robot/recovery` già presenti |

## 2. Obiettivi e non obiettivi

**Obiettivi**
1. Se il robot è occupato, la richiesta viene **accodata** e parte appena il sistema si libera.
2. Il `RobotManager` (singleton) gestisce **più sessioni** evitando inconsistenze: il robot esegue **una sola operazione alla volta**.
3. Ogni operazione è **tracciabile**: `operation_id`, `session_id`, `transaction_id`.
4. Chi vuole il vecchio comportamento lo ottiene con `queue=false` (risposta **409** immediata).

**Non obiettivi (versione 1)**
- Nessuna persistenza: dopo un riavvio la coda è vuota.
- Nessuna garanzia di **contiguità** tra operazioni della stessa sessione (vedi domanda aperta Q4).
- Nessuna autenticazione (resta un limite noto del servizio).
- Nessuna priorità tra sessioni: coda **FIFO globale**.

---

## 3. Glossario

| Termine | Significato |
|---|---|
| **Sessione** | identità di un client, `session_id` (UUID scelto dal client). Vive finché il client è attivo. |
| **Transazione** | serie di operazioni di una sessione che si conclude insieme. Ha un `transaction_id` generato dal manager. |
| **Operazione (job)** | un singolo comando hardware accodato (movimento, forza, gripper, configurazione…). Ha un `operation_id`. |
| **Worker** | l'unico thread che esegue i job, uno alla volta. |
| **Coda** | FIFO in memoria dei job in attesa. |

---

## 4. Decisioni

| # | Decisione | Stato |
|---|---|---|
| D1 | Al posto del 409, le richieste vengono **accodate** ed eseguite appena il sistema è libero | ✅ |
| D2 | **Comandi relativi accettati** in coda. Sono "relativi alla posa al momento dell'esecuzione"; la responsabilità è dell'operatore umano. Solo documentato | ✅ |
| D3 | I **controlli che dipendono dallo stato** del robot si rifanno **all'esecuzione**; quelli sui soli parametri restano immediati (400) | ✅ |
| D4 | Esiste un'**identità di sessione** (`session_id`); il manager la memorizza | ✅ |
| D5 | Quando una serie di operazioni termina, la **transazione si chiude e ne viene generata una nuova**; il manager conserva la coppia `(session_id, transaction_id)` | ✅ (regola di chiusura: ❓ Q2) |
| D6 | `queue=false` nella richiesta mantiene il comportamento 409 | ✅ (livello della configurazione: ❓ Q3) |
| D7 | Stop e recovery **non passano dalla coda**; lo stop **svuota la coda** | 🟡 |
| D8 | Se un job fallisce o il robot va in `ERROR_LOCKED`, i job in coda sono **scartati** | 🟡 |
| D9 | Lunghezza massima: **5** job totali, **3** per sessione. Se piena: **429** | 🟡 |
| D10 | **Scadenza** (TTL) di un job in coda: **60 s**; oltre, `expired` | 🟡 |
| D11 | Se una sessione scade o si disconnette, i suoi job **in coda** sono cancellati; quello **in esecuzione** finisce | 🟡 |
| D12 | **Gripper** e **configurazione** (`collision-behavior`) passano dalla coda | 🟡 |
| D13 | Coda **solo in memoria**, mai ripristinata al riavvio | 🟡 |
| D14 | Con il robot in `ERROR_LOCKED` le nuove richieste sono **rifiutate subito** (non accodate) | 🟡 |

---

## 5. Architettura

### 5.1 Vista d'insieme

```
 Frontend A ┐                         ┌───────────────────────────────────────────┐
 Frontend B ├─ HTTP/WS ─► route ─►    │ RobotManager (singleton)                  │
 Script     ┘   (green thread)  submit│  ├─ sessioni  {session_id → Session}      │
                              ──────► │  ├─ coda FIFO  [job, job, job]            │
                                      │  ├─ transazioni (aperte + storico)        │
        GET /state, /status           │  ├─ job in esecuzione                     │
        letture immediate  ◄────────  │  └─ worker (thread vero, uno solo) ──┐    │
                                      └──────────────────────────────────────┼────┘
                                                                              ▼
                                                              pylibfranka (loop 1 kHz)
```

### 5.2 Modello dei thread

| Ruolo | Tipo di thread | Cosa fa |
|---|---|---|
| Richieste HTTP / WebSocket | **green thread** (eventlet) | validano, chiamano `submit()`, rispondono subito. **Non attendono mai** la coda. |
| **Worker** | **thread vero** (`threading` originale), **uno solo** | estrae un job, lo esegue (anche loop a 1 kHz), poi passa al successivo |
| Eventi WebSocket | emessi dal worker | come oggi (`socketio.emit` dal thread nativo) |

Il worker **sostituisce** il thread creato a ogni operazione. Parte al primo `submit` (o all'avvio del manager), è `daemon` e **non deve mai morire** per un'eccezione di un job: ogni job è eseguito dentro un `try/except` che lo marca `failed`.

### 5.3 Primitive di sincronizzazione

La coda è condivisa tra **green thread** (produttori) e un **thread vero** (consumatore). Regole:

1. **Non usare `queue.Queue` importato dopo il monkey patch** (userebbe primitive cooperative). Usare un `collections.deque` protetto da un `Condition` creato col **`threading` originale** (come già fa `RobotManager` per il lock).
2. **Il `Condition` non si tiene mai durante l'esecuzione di un job né durante una chiamata hardware.** Si tiene solo per brevi sezioni critiche (inserimento, estrazione, cancellazione). Altrimenti un green thread che chiama `submit` bloccherebbe l'intero hub di eventlet.
3. **I green thread non fanno mai `wait()` sul Condition.** Il worker è l'unico che attende.
4. Per **attendere il completamento di un job da una richiesta HTTP** (vedi §8, gripper) si usa **polling cooperativo** (`socketio.sleep` / `eventlet.sleep`), non un `Event.wait()` del threading originale.

### 5.4 Pseudocodice

```text
submit(session, job, queue_flag):                       # chiamato dalla richiesta HTTP
    with cond:                                          # sezione critica brevissima
        if robot non connesso            -> rifiuta 503
        if robot in ERROR_LOCKED         -> rifiuta 409 (D14)
        if not queue_flag and (running or queue non vuota)
                                         -> rifiuta 409          # vecchio comportamento
        if len(coda) >= MAX or per_session >= MAX_SESSION
                                         -> rifiuta 429
        job.state = QUEUED ; coda.append(job) ; cond.notify()
    return job.operation_id, posizione

worker_loop():
    while True:
        with cond:
            while coda vuota: cond.wait()
            job = coda.popleft()
            if job scaduto o cancellato: marca e continue
            job.state = RUNNING ; running = job
        esegui(job)                                     # FUORI dal cond
        with cond:
            running = None
            if job fallito o robot in ERROR_LOCKED: scarta tutta la coda (D8)
            aggiorna transazione, storico
```

### 5.5 Invarianti di concorrenza (da testare)

1. Al massimo **un** job in `RUNNING`, sempre.
2. Lo **stop** imposta il flag e svuota la coda **nella stessa sezione critica**: nessun job parte dopo uno stop.
3. Il flag di stop si azzera **solo** all'avvio di un job o con il recovery, mai tra la richiesta di stop e la chiusura del job corrente.
4. Un job `QUEUED` può solo passare a: `RUNNING`, `CANCELLED`, `EXPIRED`, `DISCARDED`.
5. Il blocco hardware (`ERROR_LOCKED` dopo uno stop) resta garantito a fine job, come oggi.

---

## 6. Sessioni e transazioni

### 6.1 Identità di sessione (D4)

- Il client invia l'header **`X-Session-Id: <uuid>`** in ogni richiesta (e lo passa alla connessione WebSocket per ricevere gli eventi della propria sessione).
- Il manager tiene `sessions[session_id] = {created_at, last_seen, transaction_id, job_ids}`.
- **Scadenza per inattività** (default 120 s senza richieste né heartbeat) → sessione chiusa, i suoi job in coda cancellati (D11).
- **Header mancante** ❓ Q5: proposta, trattare la richiesta come sessione `anonymous` (una sola, condivisa), con un avviso nei log; configurabile per renderlo obbligatorio (`COBOT_REQUIRE_SESSION=true`, 400 se manca).

### 6.2 Transazione (D5)

Interpretazione adottata: **la transazione è la serie di operazioni di una sessione che si chiude insieme**, e **a ogni chiusura ne viene generata una nuova**. Il manager conserva la coppia `(session_id, transaction_id)` insieme alle operazioni.

Ciclo di vita:

```
(nessuna transazione aperta)
        │  primo job della sessione
        ▼
  transazione OPEN  (transaction_id = nuovo UUID)
        │  ... altri job della sessione ...
        │  chiusura (regola da fissare, ❓ Q2)
        ▼
  transazione CLOSED  ──► salvata nello storico (session_id, transaction_id, job_ids, esito, tempi)
        │  il job successivo della sessione
        ▼
  nuova transazione OPEN  (nuovo transaction_id)
```

**Regola di chiusura proposta** (❓ Q2), in ordine:
1. **Esplicita:** `POST /api/transactions/close` della sessione;
2. **Automatica:** quando tutti i job della sessione sono in stato terminale e nessuno è in coda;
3. **Forzata:** su stop, `ERROR_LOCKED` o scadenza della sessione (esito `aborted`).

**Storico:** in memoria, limitato (ultime 100 transazioni), consultabile con `GET /api/transactions`.

> Nota: in questa versione la transazione serve a **raggruppare e tracciare**, non a garantire che le sue operazioni siano consecutive nella coda (Q4).

---

## 7. Modello dei dati

### 7.1 Job

| Campo | Descrizione |
|---|---|
| `operation_id` | UUID |
| `session_id`, `transaction_id` | proprietario e transazione |
| `kind` | nome dell'operazione (`move_joints`, `force_insert`, `gripper_grasp`…) |
| `callable`, `args`, `kwargs` | cosa eseguire (non serializzati) |
| `state` | vedi sotto |
| `enqueued_at`, `started_at`, `finished_at` | tempi |
| `deadline` | `enqueued_at + ttl` (D10) |
| `result`, `error` | esito |
| `relative` | `true` per i comandi relativi (solo informativo, D2) |

### 7.2 Stati del job

```
            ┌──► CANCELLED   (cancellato dal proprietario, o sessione scaduta)
            ├──► EXPIRED     (TTL superato in coda)
 QUEUED ────┼──► DISCARDED   (stop, ERROR_LOCKED o fallimento di un job precedente)
            └──► RUNNING ──► SUCCEEDED | FAILED
```

`FAILED` include l'arresto software (`emergency_stop`), con gli stessi dettagli di oggi in `last_operation`.

---

## 8. Cambiamenti all'API

### 8.1 Richieste che accodano

Valgono per movimenti, forza, impedenza, pick-and-place, **gripper** (`home`, `open`, `close`, `grasp`, `release`) e **configurazione** (`collision-behavior`) (D12).

| Elemento | Dettaglio |
|---|---|
| Header | `X-Session-Id` |
| Parametro **`queue`** (booleano) | `true` (default) accoda; `false` → se il robot è occupato o la coda non è vuota, **409** immediato (D6) |
| Parametro opzionale **`ttl`** (s) | scadenza del job in coda, con massimo configurabile |

**Risposta 202**

```json
{
  "status": "accepted",
  "operation_id": "…",
  "session_id": "…",
  "transaction_id": "…",
  "queued": true,
  "position": 2,
  "operation": "move_joints"
}
```
`queued: false` e `position: 0` se parte subito.

**Codici**

| Codice | Quando |
|---|---|
| 202 | accettata (in coda o partita subito) |
| 400 | parametri non validi (controlli **non** dipendenti dallo stato) |
| 409 | `queue=false` e robot occupato; oppure robot in `ERROR_LOCKED` (D14) |
| 429 | coda piena o limite per sessione raggiunto |
| 503 | robot non connesso |

### 8.2 Nuovi endpoint

| Metodo | Endpoint | Funzione |
|---|---|---|
| GET | `/api/operations` | job in esecuzione, in coda e ultimi terminati |
| GET | `/api/operations/{id}` | stato, posizione in coda, esito di un job |
| DELETE | `/api/operations/{id}` | cancella un job **in coda**; solo il **proprietario** (stessa sessione). Un job in esecuzione non si cancella: si usa lo stop |
| GET | `/api/transactions` | storico delle transazioni `(session_id, transaction_id, …)` |
| POST | `/api/transactions/close` | chiude la transazione aperta della sessione (genera la successiva alla prossima operazione) |

### 8.3 Endpoint che **non** passano dalla coda

| Endpoint | Motivo |
|---|---|
| `POST /robot/stop` | deve agire subito; **svuota la coda** (D7). Lo stop resta **globale**: qualunque sessione può fermare tutto |
| `POST /robot/recovery` | sblocca `ERROR_LOCKED`; deve poter agire quando la coda è ferma |
| `POST /gripper/stop` | è uno stop |
| Letture: `/robot/state`, `/robot/status`, `/robot/errors`, `/gripper/state`, … | restano immediate (cache durante il movimento) |
| `connect` / `disconnect` / Desk API | non sono operazioni di movimento. `disconnect` resta **409** se c'è un job in esecuzione o in coda |

### 8.4 Gripper: sincrono o asincrono? (❓ Q7)

Oggi le route del gripper rispondono `200 {"success": …}` subito dopo l'azione. Con la coda hanno due strade:
- **A (asincrona):** rispondono 202 come le altre; l'esito arriva via evento o `GET /operations/{id}`. Cambia il contratto.
- **B (sincrona con attesa):** la richiesta attende il completamento con polling cooperativo (§5.3 punto 4) e risponde come oggi, con un timeout. **Mantiene il contratto** e, poiché l'azione gira nel worker, **risolve anche il blocco dell'hub di eventlet** oggi causato dalle chiamate `pylibfranka` sincrone nelle route.

Proposta: **B come default**, con `queue=false` per avere il vecchio comportamento.

### 8.5 Stato e lettura

`GET /api/robot/status` aggiunge:

```json
"queue": {
  "depth": 2,
  "max_depth": 5,
  "running": {"operation_id": "…", "kind": "move_joints", "session_id": "…"},
  "jobs": [{"operation_id": "…", "kind": "…", "session_id": "…", "position": 1}]
}
```
Il campo `last_operation` resta, per compatibilità.

---

## 9. Eventi WebSocket

Tutti gli eventi relativi a una operazione includono `operation_id`, `session_id`, `transaction_id`.

| Evento | Destinatari | Quando |
|---|---|---|
| `operation_queued` / `operation_started` / `operation_finished` | **stanza della sessione** proprietaria | cambio di stato |
| `operation_discarded` / `operation_expired` / `operation_cancelled` | stanza della sessione | idem |
| `motion_progress` | **tutti** i client | telemetria: ogni sessione deve poter vedere dove sta il robot |
| `emergency_stop` | **tutti** | sicurezza |
| `motion_complete`, `motion_error` | stanza della sessione + compatibilità | mantenuti con i campi nuovi |

Il client entra nella propria stanza passando `session_id` alla connessione WebSocket.

---

## 10. Interazione con le funzioni esistenti

### 10.1 Stop (D7)
1. Imposta il flag di stop **e svuota la coda nella stessa sezione critica** (tutti i job `QUEUED` → `DISCARDED`).
2. Il job in esecuzione si ferma con il meccanismo attuale (taglio immediato, `ERROR_LOCKED`).
3. L'evento `emergency_stop` riporta quanti job sono stati scartati.

### 10.2 Errore o `ERROR_LOCKED` (D8, D14)
- Se un job fallisce con blocco del robot, i job in coda sono `DISCARDED`.
- Finché il robot è in `ERROR_LOCKED`, `submit` **rifiuta subito** (409). Questo migliora anche il comportamento di oggi, in cui un comando riceve 202 e poi fallisce nel thread.
- `recovery` azzera il blocco; la coda riparte vuota.

### 10.3 Controlli che dipendono dallo stato (D3)

| Controllo | Oggi | Con la coda |
|---|---|---|
| Forma/range dei parametri | 400 immediato | **resta** 400 immediato |
| Pre-check traiettorie (limiti, velocità, singolarità) | già nel thread di movimento | **resta** all'esecuzione; il rifiuto diventa `FAILED` |
| Limite del giunto 7 nello screw (`precheck_screw_passes` nella route con `get_state().q`) | 400 immediato leggendo lo stato dalla richiesta | **si sposta all'esecuzione** (`run_screw_passes` lo ripete già); la route **non legge più** l'hardware |

Conseguenza: lo screw con rotazione oltre il giunto 7 non risponde più 400, ma accetta e poi risulta `FAILED` con il messaggio esistente. Il test `test_screw_rejects_rotation_beyond_wrist_range_immediately` va aggiornato.

### 10.4 Lettura dello stato a robot libero
Oggi `get_robot_state` prende il lock operazioni per fare `read_once`. Con il worker serve un **lock hardware** tenuto solo durante l'esecuzione di un job e nelle letture dirette. Una lettura tra due job ritarda al più di pochi millisecondi l'avvio del successivo.

### 10.5 Comandi relativi (D2)
Accettati senza restrizioni. Nella risposta 202 e in `GET /operations` il job è marcato `relative: true`, e la documentazione dell'API lo dichiara: "relativo alla posa al momento dell'esecuzione".

---

## 11. Configurazione

| Variabile | Default | Significato |
|---|---|---|
| `COBOT_QUEUE_ENABLED` | `true` | `false` ripristina ovunque il 409 (livello robot, vedi Q3) |
| `COBOT_QUEUE_MAX_DEPTH` | `5` | job totali in coda |
| `COBOT_QUEUE_MAX_PER_SESSION` | `3` | job in coda per sessione |
| `COBOT_QUEUE_TTL_SEC` | `60` | scadenza di un job in coda |
| `COBOT_QUEUE_MAX_TTL_SEC` | `300` | massimo consentito per `ttl` nella richiesta |
| `COBOT_SESSION_TTL_SEC` | `120` | inattività prima di chiudere una sessione |
| `COBOT_REQUIRE_SESSION` | `false` | `true` → 400 se manca `X-Session-Id` |
| `COBOT_TRANSACTION_HISTORY` | `100` | transazioni conservate |

---

## 12. Rischi e limiti

1. **Movimenti che partono in ritardo.** Con il 409 il client sapeva subito che nulla era partito; ora un movimento può partire fino a `ttl` secondi dopo. Mitigazioni: coda corta, TTL, coda visibile nell'interfaccia, `queue=false`.
2. **Il worker è un punto unico.** Se si blocca dentro una chiamata `pylibfranka`, tutta la coda si ferma. Serve un `GET /status` che mostri da quanto un job è in esecuzione.
3. **Un solo processo.** Il singleton e la coda sono in memoria: con più worker di un server WSGI si spezzano. Il servizio va eseguito in **un solo processo**.
4. **Lo stop non è una funzione di sicurezza certificata** (come già dichiarato).
5. **`emit` da thread nativo** sotto eventlet: già un rischio noto, ora con più eventi. Da verificare sotto carico.
6. **Stop globale.** Una sessione può fermare il lavoro di un'altra. Voluto per sicurezza.

---

## 13. Piano di implementazione (per fasi)

| Fase | Contenuto | Rischio |
|---|---|---|
| 1 | Modello `Job`, coda, worker unico, `submit()`; `run_async` mantenuto come wrapper di compatibilità | medio (thread) |
| 2 | Migrare le route di movimento/forza/impedenza/pick-and-place; spostare i controlli dipendenti dallo stato; `queue=false` | medio |
| 3 | Gripper e `collision-behavior` nella coda (con attesa cooperativa per il gripper) | **alto**: cambia il contratto delle route sincrone |
| 4 | Sessioni, transazioni, storico, header, scadenza | basso |
| 5 | Eventi con id e stanze; endpoint `/operations` e `/transactions`; stato con la coda | basso |
| 6 | Documentazione (overview, swagger) e aggiornamento dei test esistenti | basso |

Ogni fase deve lasciare i test verdi.

**Test da scrivere** (con thread veri dove serve): FIFO e un solo job `RUNNING`; coda piena (429) e limite per sessione; `queue=false` → 409; TTL e scadenza; cancellazione solo del proprietario; stop che svuota la coda in modo atomico; scarto della coda su fallimento/`ERROR_LOCKED`; rifiuto con `ERROR_LOCKED`; scadenza di sessione; ciclo di vita e storico delle transazioni; invarianti di concorrenza §5.5 con più producer simultanei; gripper sincrono con attesa cooperativa.

---

## 14. Domande aperte

| # | Domanda | Proposta |
|---|---|---|
| **Q1** | Conferma dei default 🟡 D7–D14 (stop che svuota, scarto su errore, 5/3 job, TTL 60 s, disconnessione, gripper in coda, solo memoria, rifiuto in `ERROR_LOCKED`) | confermare |
| **Q2** | **Quando si chiude una transazione?** | esplicita + automatica quando i job della sessione sono tutti terminati + forzata su stop/errore |
| **Q3** | Il flag `queue` è **per richiesta**, **per configurazione del robot** (impostato una volta alla connessione), o entrambi? | entrambi: default da configurazione, sovrascrivibile per richiesta |
| **Q4** | Le operazioni di una stessa transazione devono restare **consecutive** (nessun'altra sessione si inserisce nel mezzo)? | **no** nella v1 (FIFO globale) |
| **Q5** | Cosa fare se manca `X-Session-Id`? | sessione `anonymous` condivisa, configurabile per renderlo obbligatorio |
| **Q6** | Codice per coda piena: 429 o 503? | 429 |
| **Q7** | Gripper: sincrono con attesa (B) o asincrono (A)? | **B** |
| **Q8** | Il frontend usa già WebSocket con una stanza per sessione, o solo REST? | da verificare con chi sviluppa il frontend |
