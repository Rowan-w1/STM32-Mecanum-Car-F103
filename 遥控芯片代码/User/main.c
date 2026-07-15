#include "stm32f10x.h"
#include "remote_app.h"


int main(void)
{
    Remote_Init();
    
    while (1)
    {
        Remote_Run();
    }
}
