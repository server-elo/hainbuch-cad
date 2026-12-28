# Cycle 17 — Configurations UI & Staged Transactions Integrity

**Branch:** `fix/v19-23-manual-configurations-integrity` (base `53835f41f825125e63398c4794d7df16c1516223`)  
**Scope:** Priority 3 — Off-live staged configuration transactions (`crates/hainbuch-app/src/document/transactions.rs`), elimination of duplicate unstaged direct I/O & rebuild paths (`crates/hainbuch-app/src/ui/feature_manager.rs`), and read-only intent-emitting ConfigurationManager + Design-Table preview/validation UI with Frame-0 freshness gating (`crates/hainbuch-app/src/ui/manager_tabs.rs`).

---

## 1. Vorher / Nachher (Baseline Audit `53835f4` vs. Cycle 17 Priority 3)

### 1.1 `crates/hainbuch-app/src/document/transactions.rs` (`L481–517` Baseline)

| Bereich | Vorher (`53835f4`) | Nachher (Cycle 17) |
|---|---|---|
| **Konfigurationswechsel (`activate_configuration_*`)** | `activate_configuration_with_undo` mutierte `self.doc` direkt **vor** jedem B-Rep-/TNP-/Sketch-Rebuild und pushte sofort 1 Undo-Snapshot; bei kaputter Variante (z. B. geometrisch unmoeglicher Verrundungsradius `R=80 mm` auf DN110-Flansch) blieben `doc`, `dirty`, Undo-Stack und anschliessender `ctrl.rebuild()` beschaedigt. Aufrufer mussten manuell einen zweiten `ctrl.rebuild()` ausloesen. | Neues `activate_configuration_staged_with_undo(&mut self, cname: &str) -> Result<ConfigurationSwitchOutcome, String>` ruft **zuerst** `hainbuch_core::design_table::stage_configuration_activation_off_live(&self.doc, cname, self.mesh_quality_preset.deflection_mm())` auf. Bei `Err`: `doc`, `solid`, `mesh`, `mesh_revision`, `tnp_registry`, `undo`, `redo_labels`, `dirty`, `active_tx` bleiben **100 % unveraendert (`0` Undo)**. Bei `!staged.changed`: exakter No-op (`0` Undo). Bei `staged.changed`: installiert `staged.build` direkt ueber `apply_rebuild_output(...)` (**kein zweiter OCCT-Rebuild**) und pusht **genau 1 Undo** (`"Konfiguration: {cname}"`). Legacy-Wrapper `activate_configuration_with_undo` ist `#[cfg(test)]` und delegiert fail-closed an den gestagedten Pfad. |
| **Neue Konfiguration speichern** | Kein Controller-Helper; UI-Stellen berechneten `format!("Konfig {}", ctrl.doc.configurations.len() + 1)` — nach Loeschen von `"Konfig 1"` bei bestehender `"Konfig 2"` erzeugte `len() + 1 == 2` eine stille Ueberschreibung von `"Konfig 2"`. Keine Namensvalidierung. | Neues `save_new_configuration_with_undo(&mut self, custom_name: Option<&str>) -> Result<String, String>` nutzt `hainbuch_core::design_table::next_unique_configuration_name(&self.doc.configurations, "Konfig")` (garantiert kollisionsfrei, z. B. `"Konfig 3"`), lehnt leere/Whitespaces/Steuerzeichen/>256 Bytes/case-insensitive Duplikate fail-closed ab (`0` Undo) und pusht genau **1 Undo** bei gueltiger Anlage. |
| **Konfiguration duplizieren** | Inline-Mutation direkt im UI (`manager_tabs.rs:1007–1022`), case-sensitive Namenspruefung mit starrer `999`-Grenze und potenziellem Fallback-Konflikt (`{base}_copy`). | Neues `duplicate_configuration_with_undo(&mut self, src_name: &str) -> Result<String, String>` delegiert an case-insensitive kollisionsfreies `next_duplicate_config_name`, pusht **1 Undo** bei Erfolg und **0 Undo** bei fehlender Quelle. |
| **Design-Table-Commit (`apply_staged_design_table_with_undo`)** | Nicht vorhanden — CSV-Import mutierte `ctrl.doc` direkt ohne Off-Live-B-Rep-Pruefung, ohne Ersetzungsbestaetigung und mit blindem `ctrl.rebuild()` + Undo auch bei No-op oder inaktiven Zeilen. | Neues `apply_staged_design_table_with_undo(&mut self, batch: &StagedDesignTableBatch, confirm_replace: bool) -> Result<DesignTableCommitOutcome, String>` validiert ueber `apply_staged_design_table_batch`, pusht **0 Undo** bei Fehler/Drift/unbestaetigtem Ersetzen/No-op, pusht **genau 1 Undo** bei gueltigem Commit, installiert `rebuilt_if_active_changed` direkt (ohne zweiten Rebuild) und laesst `solid`/`mesh`/`mesh_revision`/`rebuild_cache` bei rein inaktiven Aenderungen unberuehrt. |

### 1.2 `crates/hainbuch-app/src/ui/feature_manager.rs` (`L280–395` Baseline)

| Bereich | Vorher (`53835f4`) | Nachher (Cycle 17) |
|---|---|---|
| **Direkte Datei-I/O im UI-Widget** | Direkte `rfd::FileDialog` + `std::fs::write` (`L338`) und `std::fs::read_to_string` (`L361`) innerhalb von `draw_feature_manager_contents` — umging Cycle-13-Schutz (`save_file_atomic_durable`, `read_regular_text_bounded`, Symlink-/FIFO-/Groessenlimits) und fuehrte synchronen CSV-Import direkt auf dem UI-Thread aus. | **Vollstaendig entfernt** (`0` `std::fs`-/`rfd::`-/`import_configurations_csv`-Aufrufe in `feature_manager.rs`). |
| **Direkter Wechsel & `len() + 1`** | Rief `ctrl.activate_configuration_with_undo` + `ctrl.rebuild()` sowie `len() + 1` + `ctrl.doc.save_configuration` direkt im Baum auf und gab nur `FeatureTreeAction::Toast` zurueck -> `app.rs` erhielt kein Signal fuer BVH/FEM/Drawing/Evidence/Optimize/Motion-Stale-Sync! | Emittiert explizite `FeatureTreeAction`-Varianten: `ActivateConfiguration(String)`, `SaveNewConfiguration`, `ExportConfigCsv`, `ImportConfigCsv` -> **ein** autoritativer gestagedter/asynchroner Pfad in `app.rs`. |
| **Aktive Konfigurationsanzeige** | Fallback `"Standard"` bei `active_configuration == None` war mehrdeutig gegenueber einer realen Konfiguration namens `"Standard"`. | Eindeutige Anzeige **`(Keine / Basis)`** bei `None` vs. exakter Konfigurationsname bei `Some(name)`. |

### 1.3 `crates/hainbuch-app/src/ui/manager_tabs.rs` (`L731–1030` Baseline)

| Bereich | Vorher (`53835f4`) | Nachher (Cycle 17) |
|---|---|---|
| **Direkte Mutationen & Rebuild in Tab 3** | `draw_configuration_manager_contents` nahm `&mut DocumentController` und fuehrte `save_configuration` (`len() + 1`), `activate_configuration_with_undo` + `ctrl.rebuild()`, `configurations.push(...)` und `delete_configuration_with_undo` direkt im UI-Code aus -> kein Off-Live-Staging und kein Cross-Workspace-Stale-Sync. | Nimmt nur noch **`&DocumentController`** (Compile-Time-Read-Only-Garantie!). Emittiert ausschliesslich `ConfigManagerAction`-Intents (`RequestActivate`, `RequestDuplicate`, `RequestDelete`, `RequestSaveNew`, `RequestExportCsv`, `RequestImportCsv`, `CancelDesignTableValidation`, `ConfirmCommitDesignTable`, `DiscardDesignTablePreview`). |
| **Aktive Konfigurationsanzeige** | `Aktiv: Standard` auch wenn `active_configuration == None`. | Klare, hervorgehobene Anzeige `Aktiv: <name>` (rot fett) bei aktiver benannter Konfiguration vs. `Aktiv: (Keine / Basis)` bei `None`. |
| **Design-Table-Vorschau, Ersetzen & Frame-0-Freshness** | Keine Vorschau, kein asynchroner Laufstatus, kein Abbrechen, keine Zeilen-Diagnose, keine Ersetzungsbestaetigung, kein Stale-Schutz. | Neues `DesignTableUiState` (eingebettet in `ConfigManagerState.design_table`) mit Pre-Render-**Frame-0-`sync_freshness(&ctrl.doc, ctrl.solid.as_ref())`**:<br>- Laufbadge `Validierung laeuft... (Gen #N)` + **`Validierung abbrechen`**<br>- Frame-0-Banner **`VERALTET / STALE — NEUPRUEFUNG ERFORDERLICH`** inkl. konkreter Drift-Gruende (niemals gruen!)<br>- Zeilentabelle (`Zeile`, `Konfiguration` + `Ersetzt`/`[Aktiv]`-Badges, `OK`/`FEHLER`, Volumen/Masse oder exakter B-Rep-/TNP-/Sketch-/CSV-Fehler; fehlende Werte ehrlich `n/v`)<br>- Explizite Checkbox **`Bestehende Konfigurationen ersetzen bestaetigen`** bei bestehenden Konflikten (wird bei jeder neuen Validierung/Batch zurueckgesetzt)<br>- **`Gueltige Tabelle atomar uebernehmen (1 Undo)`** fail-closed gesperrt bei Fehler, STALE, laufender Validierung, Abbruch oder unbestaetigtem Ersetzen<br>- **`Vorschau verwerfen`** (0 Mutation, 0 Undo). |

---

## 2. Oeffentliche Schnittstellen (Cycle 17 Priority 3)

### 2.1 `crates/hainbuch-app/src/document/transactions.rs`
- `pub struct ConfigurationSwitchOutcome { pub config_name: String, pub changed: bool, pub geometry_changed: bool, pub elapsed_ms: f64 }`
- `pub struct DesignTableCommitOutcome { pub configs_imported: usize, pub parameters_mapped: usize, pub active_geometry_changed: bool, pub changed: bool }`
- `DocumentController::activate_configuration_staged_with_undo(&mut self, cname: &str) -> Result<ConfigurationSwitchOutcome, String>`
- `DocumentController::save_new_configuration_with_undo(&mut self, custom_name: Option<&str>) -> Result<String, String>`
- `DocumentController::duplicate_configuration_with_undo(&mut self, src_name: &str) -> Result<String, String>`
- `DocumentController::delete_configuration_with_undo(&mut self, cname: &str) -> bool`
- `DocumentController::apply_staged_design_table_with_undo(&mut self, batch: &StagedDesignTableBatch, confirm_replace: bool) -> Result<DesignTableCommitOutcome, String>`

### 2.2 `crates/hainbuch-app/src/ui/feature_manager.rs`
- Neue `FeatureTreeAction`-Varianten: `ActivateConfiguration(String)`, `SaveNewConfiguration`, `ExportConfigCsv`, `ImportConfigCsv`.

### 2.3 `crates/hainbuch-app/src/ui/manager_tabs.rs`
- `pub struct DesignTableUiState` (`source_label`, `staged_batch`, `captured_identity`, `stale_reasons`, `validation_running`, `job_generation`, `confirm_replace_existing`, `last_error`, `last_discarded_notice`)
  - Methoden: `is_stale`, `bump_generation`, `begin_validation`, `install_staged_batch`, `mark_cancelled`, `discard_preview`, `sync_freshness`, `can_commit`.
- `pub struct ConfigManagerState { pub new_config_name: String, pub design_table: DesignTableUiState }` (Signatur von `draw_left_manager_panel` unveraendert).
- `pub enum ConfigManagerAction`: `None`, `RequestActivate(String)`, `RequestDuplicate(String)`, `RequestDelete(String)`, `RequestSaveNew(Option<String>)`, `RequestExportCsv`, `RequestImportCsv`, `CancelDesignTableValidation`, `ConfirmCommitDesignTable`, `DiscardDesignTablePreview`.

---

## 3. Verifizierte Tests & Qualitaetsgates

- **Strict Clippy** (`cargo clippy -p hainbuch-app --all-targets -- -D warnings -D dead_code -D unused_imports -D unused_variables -D unused_mut -D unreachable_code`): **PASS (`0` Warnings, `0` Errors, `1.54s`)**.
- **Formatierung & Whitespace**: `rustfmt --check` auf allen 3 bearbeiteten `.rs`-Dateien **PASS**; `git diff --check` **PASS**.
- **Zero-Panic-Policy**: **`0`** Non-Test-Treffer fuer `unwrap()`/`expect()`/`panic!()`/`todo!()`/`unimplemented!()`/`unreachable!()` in `transactions.rs`, `feature_manager.rs` und `manager_tabs.rs`.
- **Release-Testsuite** (`OMP_NUM_THREADS=1 cargo test --release -p hainbuch-app -- document::transactions::tests ui::feature_manager::tests ui::manager_tabs::tests --test-threads=1`): **`25 passed; 0 failed; 0 ignored`** (`91.43s`):
  - `document::transactions::tests`: **`12/12` PASS** (`+3` neue Cycle-17-Tests, inkl. bestehender `no_phantom_undo_on_blocked_delete_or_failed_and_noop_config_switch` 100 % gruen)
  - `ui::feature_manager::tests`: **`5/5` PASS** (`+1` neuer Multi-Frame-`egui`-Test)
  - `ui::manager_tabs::tests`: **`8/8` PASS** (`+3` neue Multi-Frame-`egui`-Tests)

### Neue Cycle-17-Tests (`+7`)
- `document::transactions::tests::staged_config_activation_rolls_back_off_live_on_broken_brep_and_commits_cleanly_with_1_undo`: Beweist Off-Live-Abbruch bei unmoeglichem positivem Verrundungsradius (`R=80 mm`) mit bit-identischem `PartDocument`, B-Rep-SHA-256, `mesh_revision`, `tnp_registry`, `0` Undo & `dirty == false`, No-op-Sicherheit (`0` Undo) sowie atomare 1-Undo-Umschaltung mit exaktem Undo-Rollback.
- `document::transactions::tests::save_new_configuration_fixes_len_plus_one_collision_and_rejects_invalid_names`: Beweist kollisionsfreies `"Konfig 3"` nach Loeschen von `"Konfig 1"` bei bestehender `"Konfig 2"`, Fail-Closed-Ablehnung leerer/Steuerzeichen-/case-insensitive-Duplikat-Namen (`0` Undo) sowie kollisionsfreies Duplizieren (`1` Undo).
- `document::transactions::tests::apply_staged_design_table_enforces_replace_confirmation_and_exact_undo_semantics`: Beweist rein inaktiven Import (`active_geometry_changed == false`, `mesh_revision` unveraendert, `1` Undo), explizite Ersetzungsbestaetigung (`confirm_replace == false` -> `Err` & `0` Undo; `true` -> `1` Undo + `active_geometry_changed == true`), identischen Re-Apply als No-op (`0` Undo), Stale-Batch-Sperre (`0` Undo) und 1-Step-Undo-Wiederherstellung.
- `ui::feature_manager::tests::feature_manager_config_controls_emit_actions_without_direct_io_or_doc_mutation`: Multi-Frame-`egui::Context::run`-Nachweis, dass `(Keine / Basis)` eindeutig angezeigt wird und `+` / `CSV exportieren` / `CSV importieren` ausschliesslich `FeatureTreeAction::{SaveNewConfiguration, ExportConfigCsv, ImportConfigCsv}` ohne direkte Datei-I/O oder Dokumentmutation emittieren.
- `ui::manager_tabs::tests::config_manager_design_table_preview_frame0_stale_blocking_and_replace_confirmation`: Multi-Frame-`egui::Context::run`-Nachweis fuer eindeutige Anzeige `Aktiv: DN110_Standard`, Vorschautabelle mit `Ersetzt`-Badge, gesperrten Commit-Button vor Checkbox, sofortige Frame-0-Freigabe nach Checkbox-Klick (`ConfirmCommitDesignTable`, `0` direkte Mutation), sofortige Frame-0-STALE-Sperre nach Live-Parameter-Edit (`VERALTET / STALE`, kein gruenes `GUELTIG —`, Klick bleibt gesperrt) sowie `Vorschau verwerfen` (`DiscardDesignTablePreview`, `0` Undo).
- `ui::manager_tabs::tests::config_manager_emits_cancel_during_running_validation_and_intent_only_card_actions`: Multi-Frame-`egui::Context::run`-Nachweis fuer `Validierung laeuft... (Gen #1)` + `Validierung abbrechen` (`CancelDesignTableValidation`) sowie rein intent-basiertes `RequestActivate("Var_B")` auf Konfigurationskarten.
- `ui::manager_tabs::tests::config_manager_renders_invalid_staged_batch_errors_and_blocks_commit`: Multi-Frame-`egui::Context::run`-Nachweis fuer gemischten CSV-Batch mit kaputter positiver Verrundung (`R=80 mm`) & unbekanntem Material (`Unobtainium`) -> `OK`/`FEHLER`-Zeilenstatus, exakte Fehlermeldungen, `UEBERNAHME GESPERRT`, kein gruenes `GUELTIG —` und gesperrter Commit-Button.

---

## 4. Ehrliche Grenzen

- Die headless `egui::Context::run`-Tests pruefen Widget-Layout, gepaintete Text-/Farb-Galleys, Button-Sperren, Frame-0-STALE-Umschaltung und Action-Emission deterministisch ohne GPU-Fensterserver; sie ersetzen keinen nativen Desktop-Startcheck.
- Staged B-Rep-Validierung und atomarer 1-Undo-Commit garantieren geometrische & transaktionale Konsistenz im CAD-Dokument, stellen jedoch keine Fertigungs-, Spannmittel- oder OEM-Freigabe dar.
