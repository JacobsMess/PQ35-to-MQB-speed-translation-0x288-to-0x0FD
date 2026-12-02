CFLAGS ?= -O2 -Wall

vag_0fd_translate: vag_0fd_translate.c
	$(CC) $(CFLAGS) -o $@ $< -lm

# 1. the CRC must match a real MK7 Golf ESP_21 frame (CB D4 1F 80 B4 29 00 00, from the forum log)
# 2. a translated 0x288 log must verify against the same CRC
test: vag_0fd_translate test_fw
	./test_fw
	./vag_0fd_translate --verify golf_mk7_0fd_sample.csv | grep -q "1 OK, 0 FAIL"
	printf 'Time Stamp,ID,Extended,Dir,Bus,LEN,D1,D2,D3,D4,D5,D6,D7,D8\n0,00000288,false,Rx,0,8,00,00,00,50,00,00,00,00\n' > /tmp/in288.csv
	./vag_0fd_translate /tmp/in288.csv /tmp/out0fd.csv > /dev/null
	grep -q "000000FD,false,Tx,0,8,74,D0,1F,82,00,28,00,00" /tmp/out0fd.csv
	./vag_0fd_translate --verify /tmp/out0fd.csv | grep -q "1 OK, 0 FAIL"
	@echo "all tests passed"

test_fw: test_fw.cpp ../CanMITM-VW2MQB-speed-wifi/vag_0fd.h ../CanMITM-VW2MQB-speed-wifi/gvret.h
	$(CXX) -O2 -Wall -Wextra -std=c++17 -o $@ $<

clean:
	rm -f vag_0fd_translate test_fw

.PHONY: test clean
