#include <zephyr/kernel.h>

int main(void)
{
	printk("Attitude sur %s\n", CONFIG_BOARD_TARGET);
	return 0;
}
