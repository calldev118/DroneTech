Web sources for Chapter 27, checked 19 December 2026. Each fact has its URL and the
words of the page (quoted), so the book's claims can be checked again.

# Fact-check research: "RC links: TBS Crossfire beside ExpressLRS" (Section 27.5)

Read 2026-12-19. Every quote below is copied from a page fetched on that day.
How each page was read:
- (curl) means the HTML was downloaded with a generic user agent and turned into plain text
  locally (tags removed, whitespace joined), so the quote is exact apart from spacing.

The book's other ExpressLRS facts come from the firmware's own source (release 4.1.0), kept in
`expresslrs-4.1.0.txt` in this folder.

---

## A. TBS Crossfire: what it is, its bands, CRSF

Source (curl): https://www.team-blacksheep.com/products/prod:crossfire_tx
Page title: "TBS Crossfire TX - Long Range R/C Transmitter — Team BlackSheep".

| Fact | Verbatim quote |
|---|---|
| Crossfire is Team BlackSheep's long-range RC link | "The TBS CROSSFIRE is a long range R/C link based on the newest RF technology, capable of self-healing two-way communications, ultra-low latency and range beyond comprehension." |
| Made and sold by Team BlackSheep (a commercial product) | Page title "TBS Crossfire TX - Long Range R/C Transmitter — Team BlackSheep"; "Developed by Experts Team BlackSheep has been notorious for long-range records"; "Viewing TBS Crossfire TX - Long Range R/C Transmitter $208.95" |
| Sub-GHz bands: 868 and 915 MHz; its protocol is CRSF | Specification table: "RF System Crossfire Frequency Band 868, 915 MHz Protocol CRSF" |
| CRSF is TBS's own (proprietary) protocol | "CRSF is TBS’s proprietary protocol between Crossfire, your radio, and your flight controller, providing ultra-low latency and high bandwidth with tight integration across Betaflight, KISS, and ArduPilot/Pixhawk platforms." |
| (Not used in the book) update rate | "Low-latency 150 Hz update rate" |

The same band line ("RF System Crossfire Frequency Band 868, 915 MHz") appears on the Micro TX V2
page, https://www.team-blacksheep.com/products/prod:crossfire_micro_tx (curl), read the same day.

## B. ExpressLRS receivers speak CRSF

Source (curl): https://www.expresslrs.org/software/serial-protocols/
Page: "Receiver Serial Protocols".

| Fact | Verbatim quote |
|---|---|
| CRSF is named after Crossfire, and ExpressLRS receivers use it | "ExpressLRS receivers can communicate using a variety of serial protocols: CRSF (Crossfire) + Inverted SBUS + Inverted SUMD DJI RS2 Pro (Modified SBUS with pre-configured limits) HoTT Telemetry Tramp SmartAudio" |
| CRSF is the normal choice; flight-controller firmware supports it | "If your hardware has CRSF protocol support, use the CRSF protocol. Most flight controller firmware have CRSF protocol support." |

Source (curl): https://www.expresslrs.org/faq/

| Fact | Verbatim quote |
|---|---|
| A serial ExpressLRS receiver appears to the flight controller as a CRSF receiver | "Serial receiver: the receiver mode is Serial (via UART) and the provider is CRSF ." |
| ExpressLRS is open source | "ExpressLRS (ELRS) is an open-source radio control link built to be extremely fast ( E xpress) and extremely sensitive ( L ong R ange S ystem)." |

## Not stated in the book, because no page read here says it

- Whether Crossfire's radio firmware is open or closed source. TBS calls the CRSF *protocol*
  proprietary; the book says only that.
- Which Crossfire band settings are legal in India. The book's sentence relies on Section 27.6’s
  own finding that 902 to 928 MHz is not licence-exempt in India, not on a TBS page.
