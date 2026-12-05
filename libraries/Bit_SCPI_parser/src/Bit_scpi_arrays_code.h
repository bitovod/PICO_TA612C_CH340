// Bit_scpi_arrays_code.h
// This file is included in Bit_scpi_parser.h
// This allows Arduino IDE users to configure options with #define directives
// Do not include Bit_scpi_parser.h here

//===============================================================================
// SCPI_String_Array member functions
//===============================================================================

// Indexing capability. Returns NULL for an invalid index.
char* SCPI_String_Array::operator[](const uint8_t index)
{
    if (index >= size_)
    {
        return NULL;
    }
    return values_[index];
}

//-------------------------------------------------------------------------------
// Append new string (LIFO stack Push).
void SCPI_String_Array::Append(char* value)
{
    overflow_error = (size_ >= storage_size);
    if (overflow_error)
    {
        return;
    }
    values_[size_] = value;
    size_++;
}

//-------------------------------------------------------------------------------
// LIFO stack Pop. Returns NULL for an empty array.
char* SCPI_String_Array::Pop()
{
    if (size_ == 0)
    {
        return NULL;
    }
    size_--;
    return values_[size_];
}

//-------------------------------------------------------------------------------
// Returns the first element of the array (NULL for an empty array).
char* SCPI_String_Array::First()
{
    if (size_ == 0)
    {
        return NULL;
    }
    return values_[0];
}

//-------------------------------------------------------------------------------
// Returns the last element of the array (NULL for an empty array).
char* SCPI_String_Array::Last()
{
    if (size_ == 0)
    {
        return NULL;
    }
    return values_[size_ - 1];
}

//-------------------------------------------------------------------------------
// Array size.
uint8_t SCPI_String_Array::Size()
{
    return size_;
}

//===============================================================================
// SCPI_Commands member functions
//===============================================================================

// Dummy constructor.
SCPI_Commands::SCPI_Commands()
{
}

//-------------------------------------------------------------------------------
// Constructor that extracts and tokenizes a command from a message.
// message : Message to process (it is modified).
//
// The message is processed until a space, tab or the end of the string is
// found, the rest is available at not_processed_message (NULL if none).
// The processed part is split on the ':' characters, the resulting parts
// (tokens) are stored in the array.
SCPI_Commands::SCPI_Commands(char* message)
{
    char* token = message;

    // Trim leading spaces and tabs
    while (isspace(*token))
    {
        token++;
    }

    // Save parameters and multicommands for later
    not_processed_message = strpbrk(token, " \t");
    if (not_processed_message != NULL)
    {
        not_processed_message[0] = '\0';
        not_processed_message++;
    }

    // Split using ':'
    token = strtok(token, ":");
    while (token != NULL)
    {
        this->Append(token);
        token = strtok(NULL, ":");
    }
}

//===============================================================================
// SCPI_Parameters member functions
//===============================================================================

// Dummy constructor.
SCPI_Parameters::SCPI_Parameters()
{
}

//-------------------------------------------------------------------------------
// Constructor that extracts and splits parameters from a message.
// message : Message to process (it is modified, may be NULL).
//
// The message is split on the ',' characters, the resulting parts
// (parameters) are stored in the array after trimming leading and trailing
// spaces and tabs.
SCPI_Parameters::SCPI_Parameters(char* message)
{
    if (message == NULL)
    {
        return;
    }

    // Split using ','
    char* parameter = strtok(message, ",");
    while (parameter != NULL)
    {
        // Trim leading spaces and tabs
        while (isspace(*parameter))
        {
            parameter++;
        }
        // Trim trailing spaces and tabs
        size_t length = strlen(parameter);
        while ((length > 0) && isspace(parameter[length - 1]))
        {
            length--;
            parameter[length] = '\0';
        }
        this->Append(parameter);
        parameter = strtok(NULL, ",");
    }
    // TODO: add support for string parameters (do not split parameters inside "")
}
