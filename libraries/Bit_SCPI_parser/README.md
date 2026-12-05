# Bit SCPI parser

Personal fork of [Vrekrer scpi parser](https://github.com/Vrekrer/Vrekrer_scpi_parser) 0.5.0 (local modified copy).

## Changes against the original
- Library renamed to `Bit_SCPI_parser`, main header is `Bit_scpi_parser.h`
  (class names `SCPI_Parser`, `SCPI_C`, `SCPI_P` are unchanged).
- `ProcessInput(interface, "")` / `GetMessage(interface, "")`: an empty
  `term_chars` string selects the **any-EOL mode**. Every CR or LF terminates
  the message, so `CR`, `LF`, `CRLF`, `LFCR`, `CRCR`, ... are all accepted.
  Empty lines are ignored and the CR/LF chars are never part of the message.
  Non-empty `term_chars` (e.g. `"\n"`, `"\r\n"`) behave as in the original.
- `BIT_SCPI_VERSION` macro (`VREKRER_SCPI_VERSION` kept as an alias).
- Source code reformatted to Allman style, only `//` comments.

## Bug fixes (v0.5.2)
- `SCPI_ARRAY_SYZE` (misspelled macro used in the original docs) is accepted
  as an alias of `SCPI_ARRAY_SIZE`; before it was silently ignored.
- Special commands enabled (`SCPI_MAX_SPECIAL_COMMANDS > 0`): any normal
  command with a parameter (e.g. `SYST:ID 5`) crashed the program (write
  through a NULL pointer while restoring the tokenized buffer). The special
  command check now works on a copy of the header.
- Special command handled: `GetMessage` returns `NULL` (the original returned
  the header, which was then executed once more as a normal command).
- Numeric suffix matching: the keyword length is no longer shortened for all
  following tokens after a `#` token was tested.
- Parameters are trimmed of trailing spaces/tabs too (not only leading).
- Empty commands (`"*IDN?;"`, `";;"`) are skipped instead of calling the
  error handler with `UnknownCommand`.
- Message buffer has room for the terminating zero, buffer length up to 65535,
  register/tree-base strings are copied with a length limit.

```cpp
#include "Bit_scpi_parser.h"

SCPI_Parser scpi;

void loop()
{
    scpi.ProcessInput(Serial, "");   // any combination of CR and LF
}
```

---

# Original README: Vrekrer scpi parser
A simple [SCPI](https://en.wikipedia.org/wiki/Standard_Commands_for_Programmable_Instruments) parser for Arduino projects.

## Features
- Small memory footprint, implemented for reduced RAM usage.
- Minimal, clean code API.
- Can process char* strings or input from any [Stream](https://www.arduino.cc/reference/en/language/functions/communication/stream/) interface like [Serial](https://www.arduino.cc/reference/en/language/functions/communication/serial) or [Ethernet](https://www.arduino.cc/en/Reference/Ethernet).
- Flash strings ([F() macro](https://www.arduino.cc/reference/en/language/variables/utilities/progmem/#_the_f_macro)) support for lower RAM usage.
- Automatic `Stream` communication errors handling (timeout, buffer overflow)


## SCPI features:
 - Commands defined using stings  
   E.g. `"MEASure:VOLTage:DC?"`
 - Short and long token forms, and upper and lower case commands  
   E.g. `"MEASURE:VOLTAGE:DC?"`, `"meas:VoLt:DC?"`
 - Numeric suffixes using the `#` character:  
   E.g. definition : `"CHANnel#:SELect"`  
   E.g. usage : `"CHAN0:SEL"`, `"chan5:sel"`, `"chan13:sel"`
 - Comma separated parameters recognition.
 - Parameters treated as text, processed by the user program.
 - Option to process large raw data parameters.