CC ?= gcc
CFLAGS ?= -O2 -Wall -Wextra -std=gnu11
JETSON = jetson/MLX90640_API.c jetson/MLX90640_I2C_Driver.c
HEADERS = $(wildcard jetson/*.h sim/*.h sim/linux/*.h)

all: mlxget_pi

# The Jetson's files are compiled as they are, without our extra warnings.
mlxget_pi: mlxget_pi.c $(JETSON) $(HEADERS)
	$(CC) $(CFLAGS) -D_GNU_SOURCE -Ijetson -c -o mlxget_pi.o mlxget_pi.c
	$(CC) -O2 -w -D_GNU_SOURCE -Ijetson -c -o api.o jetson/MLX90640_API.c
	$(CC) -O2 -w -D_GNU_SOURCE -Ijetson -c -o driver.o jetson/MLX90640_I2C_Driver.c
	$(CC) -o $@ mlxget_pi.o api.o driver.o -lpthread -lm
	rm -f mlxget_pi.o api.o driver.o

# The same sources with a simulated mux and cameras (sim/): for tests and for the Mac.
mlxget_sim: mlxget_pi.c sim/sim_i2c.c $(JETSON) $(HEADERS)
	$(CC) $(CFLAGS) -D_GNU_SOURCE -include sim/sim_redirect.h -Isim -Ijetson -c -o sim_main.o mlxget_pi.c
	$(CC) $(CFLAGS) -D_GNU_SOURCE -Isim -Ijetson -c -o sim_bus.o sim/sim_i2c.c
	$(CC) -O2 -w -D_GNU_SOURCE -Ijetson -c -o sim_api.o jetson/MLX90640_API.c
	$(CC) -O2 -w -D_GNU_SOURCE -include sim/sim_redirect.h -Isim -Ijetson -c -o sim_driver.o jetson/MLX90640_I2C_Driver.c
	$(CC) -o $@ sim_main.o sim_bus.o sim_api.o sim_driver.o -lpthread -lm
	rm -f sim_main.o sim_bus.o sim_api.o sim_driver.o

test: mlxget_sim
	python3 test_mlxget.py

clean:
	rm -f mlxget_pi mlxget_sim *.o

.PHONY: all test clean
