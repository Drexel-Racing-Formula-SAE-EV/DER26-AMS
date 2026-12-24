/*
 * Author: Mahad Faisal* (2026)
 * AMS host tests: fake terminal.
 * Included by ams_host_test_runner.c, not compiled on its own.
 */

static uint32_t fake_uart_tx_while_spi_lock;
int cli_printline(cli_device_t *dev, char *line)
{
    if((dev == NULL) || (line == NULL))
    {
        return HAL_ERROR;
    }
    size_t length = cli_bounded_strlen(line, CLI_LINESZ - 1u);
    if(dev->report_buffer != NULL)
    {
        if((length + 1u) > (dev->report_capacity - dev->report_used))
        {
            dev->report_truncated = true;
            return HAL_ERROR;
        }
        memcpy(&dev->report_buffer[dev->report_used], line, length);
        dev->report_buffer[dev->report_used + length] = '\0';
        dev->report_used += length + 1u;
        return HAL_OK;
    }
    if(fake_adbms_lock_depth != 0u)
    {
        fake_uart_tx_while_spi_lock++;
    }
    cli_capture_append((const uint8_t *)line, (uint16_t)length);
    cli_capture_append((const uint8_t *)"\n", 1u);
    return HAL_OK;
}

void cli_device_init(cli_device_t *dev, UART_HandleTypeDef *huart)
{
    if(dev == NULL)
    {
        return;
    }
    memset(dev, 0, sizeof(*dev));
    dev->huart = huart;
}

HAL_StatusTypeDef cli_uart_start_rx(cli_device_t *dev)
{
    return (dev != NULL) ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef cli_uart_service_rx(cli_device_t *dev)
{
    return (dev != NULL) ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef cli_uart_force_recover(cli_device_t *dev)
{
    if(dev == NULL)
    {
        return HAL_ERROR;
    }
    dev->rx_recovery_count++;
    return HAL_OK;
}

void cli_uart_note_error(cli_device_t *dev, uint32_t error_code)
{
    if((dev != NULL) && (error_code != HAL_UART_ERROR_NONE))
    {
        dev->uart_error_count++;
        dev->uart_last_error = error_code;
    }
}

void cli_uart_diag_clear(cli_device_t *dev)
{
    if(dev != NULL)
    {
        dev->uart_error_count = 0u;
        dev->uart_last_error = HAL_UART_ERROR_NONE;
        dev->rx_recovery_count = 0u;
    }
}

int tokenize(char *s, char *toks[], int maxtoks, char *delim)
{
    int count = 0;
    if((s == NULL) || (toks == NULL) || (delim == NULL) || (maxtoks <= 0))
    {
        return 0;
    }
    char *tok = strtok(s, delim);
    while((tok != NULL) && (count < (maxtoks - 1)))
    {
        toks[count++] = tok;
        tok = strtok(NULL, delim);
    }
    toks[count] = NULL;
    return count;
}
