#if defined(APP_NRF_TRANSMITTER)
#include "radio_tx.h"
#else
#include "flight.h"
#endif

int main(void)
{
#if defined(APP_NRF_TRANSMITTER)
    RadioTx_Run();
#else
    Flight_Run();
#endif
    for (;;) {}
}
