// Bit_scpi_parser_special_code.h
// This file is included in Bit_scpi_parser.h
// This allows Arduino IDE users to configure options with #define directives
// Do not include Bit_scpi_parser.h here

#if SCPI_MAX_SPECIAL_COMMANDS

//-------------------------------------------------------------------------------
// Registers a new valid special command and associates a procedure to it.
// command : New valid command.
// caller  : Procedure associated to the valid command.
//
// A special command is executed as soon as its header followed by the first
// space is received. The procedure then reads the rest of the message from
// the interface by itself (see the RawData_Parameters example).
void SCPI_Parser::RegisterSpecialCommand(char* command, SCPI_special_caller_t caller)
{
    if (special_codes_size_ >= max_special_commands)
    {
        setup_errors.special_command_overflow = true;
        return;
    }

    SCPI_Commands command_tokens(command);
    for (uint8_t i = 0; i < command_tokens.Size(); i++)
    {
        this->AddToken_(command_tokens[i]);
    }
    scpi_hash_t code = this->GetCommandCode_(command_tokens);

    // Check for errors
    if (code == unknown_hash)
    {
        code = invalid_hash;
    }
    bool overflow_error = command_tokens.overflow_error;
    overflow_error |= (tree_length_ + command_tokens.Size()) > command_tokens.storage_size;
    setup_errors.branch_overflow |= overflow_error;
    if (overflow_error)
    {
        code = invalid_hash;
    }

    valid_special_codes_[special_codes_size_] = code;
    special_callers_[special_codes_size_] = caller;
    special_codes_size_++;
}

//-------------------------------------------------------------------------------
// RegisterSpecialCommand version with RAM string support.
// Example:
//   my_instrument.RegisterSpecialCommand("GET:DATA", &getData);
// For lower RAM usage use the Flash strings version.
void SCPI_Parser::RegisterSpecialCommand(const char* command, SCPI_special_caller_t caller)
{
    strncpy(msg_buffer_, command, buffer_length);
    msg_buffer_[buffer_length] = '\0';
    this->RegisterSpecialCommand(msg_buffer_, caller);
}

//-------------------------------------------------------------------------------
// RegisterSpecialCommand version with Flash strings (F() macro) support.
// Example:
//   my_instrument.RegisterSpecialCommand(F("GET:DATA"), &getData);
void SCPI_Parser::RegisterSpecialCommand(const __FlashStringHelper* command, SCPI_special_caller_t caller)
{
    strncpy_P(msg_buffer_, (const char*)command, buffer_length);
    msg_buffer_[buffer_length] = '\0';
    this->RegisterSpecialCommand(msg_buffer_, caller);
}

#endif
