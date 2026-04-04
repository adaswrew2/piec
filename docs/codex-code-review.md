# Codex code review dla tego repo

To repo jest gotowe pod review PR-ow w GitHub.

## Co jest przygotowane

- `/.github/PULL_REQUEST_TEMPLATE.md`
- `/.github/CODEOWNERS`

## Czego jeszcze potrzebujesz poza repo

Tego nie da sie wlaczyc samym commitem w repo:

1. Polacz GitHub z ChatGPT / Codex na swoim koncie.
2. Upewnij sie, ze Codex ma dostep do repo `adaswrew2/piec`.
3. Otworz pull request w GitHub.
4. Dodaj komentarz:

```text
@codex review
```

albo bardziej precyzyjnie:

```text
@codex review Sprawdz regresje w logice pieca, alarmach, RS485 i UI mobilnym.
```

## Jak pisac dobre prosby o review

Najlepiej dopisac:

- ktore obszary sa najbardziej ryzykowne
- co bylo testowane
- czego review ma szukac

Przyklady:

```text
@codex review Skup sie na ryzyku regresji w STM i backendzie. Sprawdz logike alarmow, fan, afterburner i setpoints persistence.
```

```text
@codex review Sprawdz tylko frontend i analiza. Szukaj bledow layoutu mobilnego, stanu widgetow i wydajnosci timeline.
```

## Co review powinno sprawdzac w tym repo

- `CM7/`:
  alarmy, stany pieca, afterburner, pompy, DS18, Modbus, watchdogi, persist
- `tmp_rpi_sure_ctrl/app.py`:
  status parsing, sync setpoints, API, audit, analiza
- `tmp_rpi_sure_ctrl/index.html`:
  responsywnosc, stany UI, kiosk, panele sterowania
- `tmp_rpi_sure_ctrl/analysis.html`:
  timeline, klasyfikacja cykli, wydajnosc
- `arduino/`:
  stabilnosc Modbus, mapowanie rejestrow, odpornosc na flapping

## Dobra praktyka

Do kazdego wiekszego PR dopisz w opisie:

- co zmieniono
- jak to testowano
- czy byl flash firmware / deploy na RPi
- czy jest plan rollbacku
