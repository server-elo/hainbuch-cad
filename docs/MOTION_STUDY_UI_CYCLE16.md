# Cycle 16 — Assembly Motion Study UI Integrity (`workspaces/assembly.rs`)

**Branch:** `fix/v19-22-manual-motion-integrity` (base `ecb874b7b3b11521deca61f85fcbab565c390731`)  
**Scope:** Priority 3 — Non-blocking Motion Study UI, Frame-0 Freshness Invalidation, Honest 6-State Status Display, and Safe Non-Mutating Frame Preview in `crates/hainbuch-app/src/workspaces/assembly.rs`.

---

## 1. Vorher / Nachher (Baseline Audit vs. Cycle 16 UI)

| Bereich | Vorher (`ecb874b7`, `assembly.rs:2041–2177`) | Nachher (Cycle 16, `ui_motion_study_panel`) |
|---|---|---|
| **Ausfuehrung / UI-Thread** | Synchroner Aufruf von `hainbuch_core::assembly::run_motion_study(...)` direkt in `ui_assembly` -> UI-Freeze waehrend OCCT-B-Rep- & Kollisionssweep, kein Laufstatus, kein Abbrechen. | Synchroner Aufruf **vollstaendig entfernt**. Nicht-blockierende Aktionen ueber `AssemblyUiAction::{RunMotionStudy, CancelMotionStudy, ApplyMotionPreviewPose}`, laufender Statusindikator (`Gen #N`) + **`Abbrechen`**-Button. |
| **Zielkomponente** | Impliziter Fallback auf `selected_comp` / erstes freies Teil ohne UI-Auswahl; gleichnamige Bauteile nicht eindeutig unterscheidbar. | Expliziter `ComponentId`-Selector (`motion_target_comp_id`) mit eindeutiger Anzeige **`#{id} {name}`** (inkl. `[FIX]` / `[UNTERDR.]`) + `Auto (Auswahl / frei)`-Modus. Geloeschte Ziel-IDs schlagen fail-closed fehl. |
| **Achse, Bereich, Schritte** | Nur `X`/`Y`/`Z` am Komponenten-Ursprung; kuenstliche Obergrenze `2..=24` Schritte; keine Endlichkeitspruefung (`NaN`/`Inf`). | `X`/`Y`/`Z` **plus** `Freie Achse (f64)` fuer benutzerdefinierten Ursprung `[Ox, Oy, Oz]` (mm) & normierten Richtungsvektor `[Dx, Dy, Dz]`; erweiterter Schrittbereich **`2..=360`**; strikte `is_finite()`- & Nullvektor-Pruefung vor Job-Start. |
| **Abdeckungsmodus** | Nur implizite diskrete Stichproben (Zwischenraeume ungeprueft, dennoch gruen als `"Kollisionsfrei!"` markiert). | Expliziter Modus-Wahlschalter: **`Konservative Intervallpruefung`** (`ConservativeInterval`, Standard) vs. **`Nur Stichproben`** (`DiscreteSamplesOnly`). |
| **Freshness / Stale-Schutz** | `motion_report` wurde bei Eingabe-, Pose-, Mate-, Fix-, Unterdrueckungs-, Muster-, Konfigurations- oder Explosionsaenderungen **nie** invalidiert -> veraltetes gruenes `"Kollisionsfrei!"` blieb unbegrenzt sichtbar. | Stamped `MotionStudyRequestIdentity` + Pre-Render **`sync_motion_freshness()`** in `ui_assembly` **vor** Status-Banner, Scrubber und Apply-Button -> **Frame-0** rotes Banner **`VERALTET / STALE — NEUBERECHNUNG ERFORDERLICH`** mit konkreten Drift-Ursachen; Apply sofort gesperrt. |
| **Status-Ehrlichkeit** | Binaer `if any_collision { rot } else { CAD_GREEN "Kollisionsfrei!" }` — leere Frames, Fehler, Warnungen, Fix-/Limit-Verletzungen und ungepruefte Zwischenraeume erschienen gruen (`unwrap_or(0.0)` zeigte sogar `0.00 mm`). | Vollstaendige 6-Zustands-Anzeige ohne Wildcard (`Colliding`, `VerifiedRange`, `SampledOnly`, `IncompleteUnverified`, `Cancelled`, `Failed`) plus `STALE`. Gruen (`CAD_GREEN`) **ausschliesslich** fuer frisches `VerifiedRange`. Fehlende Werte als `n/v`. |
| **Frame-Vorschau & Apply** | Nur 1-zeilige Textzusammenfassung; keine Frame-Inspektion und keine sichere Pose-Uebernahme. | Rein visuelle Frame-Vorschau (`motion_preview_frame_idx`, `<` / Slider / `>`, **0 Dokument-Mutation, 0 Undo**) + expliziter **`Vorschau-Position uebernehmen (1 Undo)`**-Button (nur aktiv bei frischem Bericht, `!running`, `frame.valid == true`, Status != `Failed`/`Cancelled`). |

---

## 2. Oeffentliche UI-Schnittstelle (`workspaces/assembly.rs`)

### `AssemblyUiAction`
- `AssemblyUiAction::None`
- `AssemblyUiAction::OpenCalculixLabFromAssembly`
- `AssemblyUiAction::RunMotionStudy { config: MotionStudyConfig, identity: MotionStudyRequestIdentity }`
- `AssemblyUiAction::CancelMotionStudy`
- `AssemblyUiAction::ApplyMotionPreviewPose { frame_index: usize }`

### Neue Felder auf `AssemblyWorkspaceState`
- `motion_coverage_mode: MotionCoverageMode` (Default: `ConservativeInterval`)
- `motion_target_comp_id: Option<ComponentId>` (Default: `None`, Fallback auf `selected_comp` -> erste unfixierte nicht-unterdrueckte Komponente)
- `motion_use_custom_axis: bool`, `motion_custom_origin_mm: [f64; 3]`, `motion_custom_axis_dir: [f64; 3]`
- `motion_captured_identity: Option<MotionStudyRequestIdentity>`
- `motion_stale_reasons: Vec<String>`
- `motion_job_running: bool`, `motion_job_generation: u64`
- `motion_preview_frame_idx: Option<usize>`
- `motion_last_discarded_notice: Option<String>`, `motion_last_error: Option<String>`

### Hilfsmethoden fuer `ui_assembly` & `app.rs`
- `resolved_motion_target_id(&self) -> Option<ComponentId>`
- `build_motion_study_config(&self) -> Result<MotionStudyConfig, String>`
- `compute_live_motion_identity(&self) -> Option<MotionStudyRequestIdentity>`
- `sync_motion_freshness(&mut self) -> bool`
- `can_apply_motion_preview_frame(&self, frame_index: usize) -> Result<(), String>`
- `install_motion_study_report(&mut self, report: MotionStudyReport, identity: MotionStudyRequestIdentity)`
- `mark_motion_study_cancelled(&mut self, notice: impl Into<String>)`
- `bump_motion_generation(&mut self) -> u64`

---

## 3. Ehrliche 6-Zustands- & Stale-Darstellung (Zero False-Green)

| Zustand | Banner-Titel | Farbe | Apply-Button | Details |
|---|---|---|---|---|
| **STALE / Drift** | `VERALTET / STALE — NEUBERECHNUNG ERFORDERLICH` | Rot / Amber | **Gesperrt** | Exakte Drift-Gruende (`diff_reasons_de` / Eingabefehler), niemals gruen. |
| `Colliding` | `KOLLISION ERKANNT` | Rot (`HAINBUCH_RED`) | Nur wenn `frame.valid` | Kollisionspaar (`#A <-> #B`), Stichprobenwert, Klammer-Intervall & Toleranz, Kontakt-/Naeherungspunkte (mm), Durchdringungsvolumen, Min. Abstand, Timing. |
| `VerifiedRange` | `BEREICH KONSERVATIV GEPRUEFT (KEINE KOLLISION)` | Gruen (`CAD_GREEN`) | Aktiv (wenn `frame.valid`) | Verifizierter Bereich, zertifizierte Intervalle, adaptive Auswertungen, Min. Abstand, `compute_ms` & `occt_mutex_wait_ms`, expliziter Nicht-Maschinenfreigabe-Hinweis. |
| `SampledOnly` | `NUR STICHPROBEN GEPRUEFT (ZWISCHENRAEUME UNGEPRUEFT)` | Amber / Blau (niemals gruen!) | Aktiv (wenn `frame.valid`) | Stichproben-Anzahl, Min. Stichproben-Abstand, explizite Warnung zu ungeprueften Zwischenraeumen. |
| `IncompleteUnverified` | `UNVOLLSTAENDIG / NICHT VERIFIZIERT` | Rot / Amber | Nur fuer gueltige Einzelframes | Gueltige/ungueltige Frames, zertifizierte/unzertifizierte Intervalle, exakte `unverified_reasons` & Warnungen. |
| `Cancelled` | `ABGEBROCHEN` | Amber (`CAD_AMBER`) | **Gesperrt** | Teil-Auswertungen & Timing, keine gruene Aussage. |
| `Failed` | `FEHLGESCHLAGEN` | Rot (`HAINBUCH_RED`) | **Gesperrt** | Exakte Fehler- & Warnmeldungen, keine gruene Aussage. |

---

## 4. Frame-0-Invalidierungsreihenfolge in `ui_assembly`

1. Komponenten-, Pose-, Unterdrueckungs-, Fixier-, Muster-, Konfigurations-, Undo/Redo- und Mate-Aenderungen (inkl. Komponenten-/Muster-/Mate-Loeschung und Mate-Umkehr) werden **vor** `ui_motion_study_panel` auf `state.assembly` angewendet und geloest.
2. Innerhalb von `ui_motion_study_panel` werden zuerst die Studien-Eingabefelder (Ziel-`ComponentId`, Abdeckungsmodus, Linear/Rotation, Achse / freie `f64`-Achse, Start/Ende, Schritte `2..=360`) gezeichnet.
3. Direkt danach und **vor** Run/Cancel-Buttons, Status-Banner, Frame-Scrubber und Apply-Button wird `state.sync_motion_freshness()` ausgefuehrt.
4. Dadurch existiert bei **keiner** Eingabe-, Mate-, Komponenten- oder Undo/Redo-Aenderung ein einziger veralteter gruener Frame (Frame-0-Garantie).

---

## 5. Verifizierte UI-Tests (`crates/hainbuch-app/src/workspaces/assembly.rs`)

- `motion_study_ui_config_validation_duplicate_ids_and_custom_axis`: Eindeutige `#{id} {name}`-Auswahl bei gleichnamigen Komponenten, `2..=360` Schritte, freie `f64`-Achse + Normalisierung, Fail-Closed-Ablehnung fuer `NaN`/`Inf`/Nullvektor/fehlende Ziel-ID/Schrittgrenzen inkl. gesperrtem Start-Button.
- `motion_study_ui_frame0_stale_invalidation_on_every_mutation`: Multi-Frame `egui::Context::run`-Nachweis fuer **16 direkte Eingabe-/Mate-/Komponenten-Mutationen + Undo** mit Frame-0-STALE-Banner, 0 gruenem `"Kollisionsfrei"`/`"BEREICH KONSERVATIV GEPRUEFT"` und gesperrtem Apply-Button.
- `motion_study_ui_honest_six_states_zero_false_green`: Vollstaendiger Farbsafe- & Text-Nachweis ueber alle 6 `MotionStudyStatus`-Varianten (`Colliding`, `VerifiedRange`, `SampledOnly`, `IncompleteUnverified`, `Cancelled`, `Failed`).
- `motion_study_ui_nonblocking_run_cancel_and_pure_preview_scrubber`: Nicht-blockierendes `RunMotionStudy`, laufender Zustand + `CancelMotionStudy`, rein visuelles Frame-Scrubbing (bit-identischer `ContentHash`, `0` Undo, unveraenderte `doc_generation`/`revision`), explizites `ApplyMotionPreviewPose`, sowie Fail-Closed-Sperre bei `frame.valid == false`.

---

## 6. Ehrliche Systemgrenzen

- Auch `BEREICH KONSERVATIV GEPRUEFT (KEINE KOLLISION)` ist ausschliesslich ein geometrisches Starrkoerper-Kollisions- & Abstands-Screening — **keine** reale CNC-Maschinen-, Spannmittel- oder Betriebsfreigabe (keine Werkstueck-/Werkzeugverformung, keine Dynamik/Traegheit, keine Steuerungskinematik).
- Die headless `egui::Context::run`-Tests verifizieren Widget-Zustand, gepaintete Text-/Farb-Galleys, Button-Sperren und Action-Emission deterministisch ohne GPU-Fensterserver; sie ersetzen keinen nativen Desktop-Startcheck.
