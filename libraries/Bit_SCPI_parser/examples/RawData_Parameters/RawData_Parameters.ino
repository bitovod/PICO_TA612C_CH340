// Bit_scpi_parser library (fork of Vrekrer_scpi_parser).
// SCPI Special Commands example.
//
// Demonstrates how to set up and use special commands.
// Special commands allow the user to write custom code for reading and
// processing the message parameters.
//
// This can be used for:
//   - Read strings or raw data that contain special characters.
//   - Read data larger than the input buffer.
//   - Real time processing of the data.
//   - etc.

// For using special commands, SCPI_MAX_SPECIAL_COMMANDS must be defined.
// See the Configuration_Options example for further information.
// We will use only one special command here.
#define SCPI_MAX_SPECIAL_COMMANDS 1     // default 0

#include "Arduino.h"
#include "Bit_scpi_parser.h"

SCPI_Parser my_instrument;

void setup()
{
    my_instrument.RegisterCommand(F("*IDN?"), &Identify);
    my_instrument.RegisterCommand(F("ECHO:NORMal"), &NormalEcho);
    my_instrument.RegisterCommand(F("ECHO:NORMal?"), &NormalEcho);
    my_instrument.RegisterSpecialCommand(F("ECHO:SPEcial"), &SpecialEcho);

    Serial.begin(9600);
}

void loop()
{
    my_instrument.ProcessInput(Serial, "");     // "" = any combination of CR and LF
}

void Identify(SCPI_C commands, SCPI_P parameters, Stream& interface)
{
    interface.println(F("Bit,SCPI Special Commands Example,#00," BIT_SCPI_VERSION));
}

//-------------------------------------------------------------------------------
// Normal handler definition.
// This procedure is called when the termination chars (here any CR/LF) or
// the multicommand (';') char are received.
// The main loop is not stopped until all the message is received.
// The received commands are split using ':'.
// The received parameters are split using ',' and leading/trailing spaces
// are ignored.
// If a timeout or buffer overflow error happens, the entire received message
// is discarded, and this procedure is not called.
void NormalEcho(SCPI_C commands, SCPI_P parameters, Stream& interface)
{
    // Here we print the received commands.
    for (uint8_t i = 0; i < commands.Size(); i++)
    {
        interface.print(commands[i]);
        if (i < commands.Size() - 1)
        {
            interface.print(":");
        }
        else
        {
            interface.print(" ");
        }
    }

    // Here we print the received parameters.
    for (uint8_t i = 0; i < parameters.Size(); i++)
    {
        interface.print(parameters[i]);
        if (i < parameters.Size() - 1)
        {
            interface.print(", ");
        }
    }
    interface.println();
}

//-------------------------------------------------------------------------------
// Special handler definition.
// This procedure is called when the first ' ' (space) is received.
// This only includes the command string.
// The main loop is stopped without reading the parameters.
// Note: the function template includes only commands and interface.
void SpecialEcho(SCPI_C commands, Stream& interface)
{
    // Same as in NormalEcho, here we print the received commands.
    for (uint8_t i = 0; i < commands.Size(); i++)
    {
        interface.print(commands[i]);
        if (i < commands.Size() - 1)
        {
            interface.print(":");
        }
        else
        {
            interface.print(" ");
        }
    }

    // Here we print back to the interface all the received chars
    // until CR or LF is received.
    // Caution!! Infinite loop.
    // Any unexpected or missing data should be handled here.
    while (true)
    {
        if (interface.available())
        {
            char c = (char)interface.read();
            if ((c == '\r') || (c == '\n'))
            {
                break;
            }
            interface.print(c);
        }
    }
    interface.println();
}

// A space ' ' after the command string is needed to trigger a special command.
// "ECHO:SPEcial;" or "ECHO:SPEcial<CR/LF>" will not call SpecialEcho.
