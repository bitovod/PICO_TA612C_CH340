// Bit_scpi_parser.h
// Main header file of the Bit_SCPI_parser library.
// Personal fork of Vrekrer_scpi_parser 0.5.0 (MIT license, see LICENSE).
//
// All the implementation code is included at the end of this file, so the
// configuration macros below can be overridden with #define directives placed
// in the sketch BEFORE #include "Bit_scpi_parser.h".

#ifndef BIT_SCPI_PARSER_H_
#define BIT_SCPI_PARSER_H_

#define BIT_SCPI_VERSION "v0.5.2-bit"
// Alias kept for compatibility with code written for the original library
#define VREKRER_SCPI_VERSION BIT_SCPI_VERSION

// Backward compatibility: the original documentation (and many sketches) use
// the misspelled macro SCPI_ARRAY_SYZE, which was silently ignored.
// It is accepted here as an alias of SCPI_ARRAY_SIZE.
#if !defined(SCPI_ARRAY_SIZE) && defined(SCPI_ARRAY_SYZE)
    #define SCPI_ARRAY_SIZE SCPI_ARRAY_SYZE
#endif

// Max branch size of the command tree and max number of parameters.
#ifndef SCPI_ARRAY_SIZE
    #define SCPI_ARRAY_SIZE 4
#endif

// Max number of valid tokens.
#ifndef SCPI_MAX_TOKENS
    #define SCPI_MAX_TOKENS 35
#endif

// Max number of registered commands.
#ifndef SCPI_MAX_COMMANDS
    #define SCPI_MAX_COMMANDS 60
#endif

// Max number of registered special commands.
#ifndef SCPI_MAX_SPECIAL_COMMANDS
    #define SCPI_MAX_SPECIAL_COMMANDS 0
#endif

// Length of the message buffer (max 65535).
#ifndef SCPI_BUFFER_LENGTH
    #define SCPI_BUFFER_LENGTH 255
#endif

// Integer size used for hashes.
#ifndef SCPI_HASH_TYPE
    #define SCPI_HASH_TYPE uint16_t
#endif

#include "Arduino.h"

//===============================================================================
// Variable size string array class.
//
// The array is filled using the Append method (acts as a LIFO stack Push).
// Values can be extracted (and removed) using the Pop function (LIFO stack Pop).
// Both Append and Pop modify the Size of the array.
// Values can be read (without removing them) using the following methods:
//   First() : Returns the first value appended to the array.
//   Last()  : Returns the last value appended to the array.
//   Indexing (e.g. my_array[1] to get the second value of the array).
//
// The max size of the array is defined by SCPI_ARRAY_SIZE.
class SCPI_String_Array
{
    public:
        char* operator[](const uint8_t index);          // Indexing capability
        void Append(char* value);                       // Append new string (LIFO stack Push)
        char* Pop();                                    // LIFO stack Pop
        char* First();                                  // Returns the first element of the array
        char* Last();                                   // Returns the last element of the array
        uint8_t Size();                                 // Array size
        bool overflow_error = false;                    // Storage overflow error
        const uint8_t storage_size = SCPI_ARRAY_SIZE;   // Max size of the array

    protected:
        uint8_t size_ = 0;                              // Internal array size
        char* values_[SCPI_ARRAY_SIZE];                 // Storage of the strings
};

//===============================================================================
// String array class used to store the tokens of a command.
class SCPI_Commands : public SCPI_String_Array
{
    public:
        // Dummy constructor.
        SCPI_Commands();
        // Constructor that extracts and tokenizes a command from a message
        SCPI_Commands(char* message);
        // Not processed part of the message after the constructor is called
        // (NULL if nothing is left).
        char* not_processed_message = NULL;
};

//===============================================================================
// String array class used to store the parameters found after a command.
class SCPI_Parameters : public SCPI_String_Array
{
    public:
        // Dummy constructor.
        SCPI_Parameters();
        // Constructor that extracts and splits parameters from a message
        SCPI_Parameters(char* message);
        // Not processed part of the message after the constructor is called
        // (NULL if nothing is left).
        char* not_processed_message = NULL;
};

// Alias of SCPI_Commands.
using SCPI_C = SCPI_Commands;

// Alias of SCPI_Parameters.
using SCPI_P = SCPI_Parameters;

// Function template used with SCPI_Parser::RegisterCommand.
using SCPI_caller_t = void(*)(SCPI_Commands, SCPI_Parameters, Stream&);
// Function template used with SCPI_Parser::RegisterSpecialCommand.
using SCPI_special_caller_t = void(*)(SCPI_Commands, Stream&);

// Integer size used for hashes.
using scpi_hash_t = SCPI_HASH_TYPE;

//===============================================================================
// Main class of the Bit_SCPI_parser library.
class SCPI_Parser
{
    public:
        // Constructor
        SCPI_Parser();
        // Change the TreeBase for the next RegisterCommand calls
        void SetCommandTreeBase(char* tree_base);
        // SetCommandTreeBase version with RAM string support
        void SetCommandTreeBase(const char* tree_base);
        // SetCommandTreeBase version with Flash strings (F() macro) support
        void SetCommandTreeBase(const __FlashStringHelper* tree_base);
        // Registers a new valid command and associates a procedure to it
        void RegisterCommand(char* command, SCPI_caller_t caller);
        // RegisterCommand version with RAM string support
        void RegisterCommand(const char* command, SCPI_caller_t caller);
        // RegisterCommand version with Flash strings (F() macro) support
        void RegisterCommand(const __FlashStringHelper* command, SCPI_caller_t caller);
        // Set the function to be used by the error handler
        void SetErrorHandler(SCPI_caller_t caller);

        // SCPI Error codes.
        enum class ErrorCode
        {
            NoError,            // No error
            UnknownCommand,     // Unknown command received
            Timeout,            // Timeout before receiving the termination chars
            BufferOverflow,     // Message buffer overflow
        };
        // Variable that holds the last error code.
        ErrorCode last_error = ErrorCode::NoError;

        // Process a message and execute it if a valid command is found
        void Execute(char* message, Stream& interface);
        // Gets a message from a Stream interface and executes it
        // term_chars = "" accepts any combination of CR and LF as terminator
        void ProcessInput(Stream& interface, const char* term_chars);
        // Gets a message from a Stream interface
        // term_chars = "" accepts any combination of CR and LF as terminator
        char* GetMessage(Stream& interface, const char* term_chars);
        // Prints registered tokens and command hashes to the interface
        void PrintDebugInfo(Stream& interface);

        // Magic number used for hashing the commands
        scpi_hash_t hash_magic_number = 37;
        // Magic offset used for hashing the commands
        scpi_hash_t hash_magic_offset = 7;
        // Timeout, in milliseconds, for GetMessage and ProcessInput
        unsigned long timeout = 10;

        #if SCPI_MAX_SPECIAL_COMMANDS
        // Registers a new valid special command and associates a procedure to it
        void RegisterSpecialCommand(char* command, SCPI_special_caller_t caller);
        // RegisterSpecialCommand version with RAM string support
        void RegisterSpecialCommand(const char* command, SCPI_special_caller_t caller);
        // RegisterSpecialCommand version with Flash strings (F() macro) support
        void RegisterSpecialCommand(const __FlashStringHelper* command, SCPI_special_caller_t caller);
        #endif

    protected:
        // Length of the message buffer
        const uint16_t buffer_length = SCPI_BUFFER_LENGTH;
        // Max number of valid tokens
        const uint8_t max_tokens = SCPI_MAX_TOKENS;
        // Max number of registered commands
        const uint8_t max_commands = SCPI_MAX_COMMANDS;

        // Internal errors container
        struct internal_errors
        {
            bool command_overflow = false;          // Command storage overflow error
            bool token_overflow = false;            // Token storage overflow error
            bool branch_overflow = false;           // Branch (SCPI_Commands) storage overflow error
            bool special_command_overflow = false;  // Special command storage overflow error
        } setup_errors;

        // Hash result for unknown commands
        const scpi_hash_t unknown_hash = 0;
        // Hash reserved for invalid commands
        const scpi_hash_t invalid_hash = 1;

        // Add a token to the tokens' storage
        void AddToken_(char* token);
        // Get a hash from a command
        scpi_hash_t GetCommandCode_(SCPI_Commands& commands);

        // Number of stored tokens
        uint8_t tokens_size_ = 0;
        // Storage for tokens
        char* tokens_[SCPI_MAX_TOKENS];
        // Number of registered commands
        uint8_t codes_size_ = 0;
        // Registered commands' hash storage
        scpi_hash_t valid_codes_[SCPI_MAX_COMMANDS];
        // Pointers to the functions called when a valid command is received
        // (the last item is the error handler)
        SCPI_caller_t callers_[SCPI_MAX_COMMANDS + 1];
        // TreeBase branch's hash used when calculating hashes (0 for root)
        scpi_hash_t tree_code_ = 0;
        // TreeBase branch's length (0 for root)
        uint8_t tree_length_ = 0;
        // Message buffer (+1 for the terminating zero)
        char msg_buffer_[SCPI_BUFFER_LENGTH + 1];
        // Length of the read message
        uint16_t message_length_ = 0;
        // Variable used for checking timeout errors
        unsigned long time_checker_ = 0;

        #if SCPI_MAX_SPECIAL_COMMANDS
        // Max number of registered special commands
        const uint8_t max_special_commands = SCPI_MAX_SPECIAL_COMMANDS;
        // Number of registered special commands
        uint8_t special_codes_size_ = 0;
        // Registered special commands' hash storage
        scpi_hash_t valid_special_codes_[SCPI_MAX_SPECIAL_COMMANDS];
        // Pointers to the functions called when a special command is received
        SCPI_special_caller_t special_callers_[SCPI_MAX_SPECIAL_COMMANDS];
        #endif
};

// Include the implementation code here.
// This allows Arduino IDE users to configure options with #define directives.
#include "Bit_scpi_arrays_code.h"
#include "Bit_scpi_parser_code.h"
#include "Bit_scpi_parser_special_code.h"

#endif // BIT_SCPI_PARSER_H_
