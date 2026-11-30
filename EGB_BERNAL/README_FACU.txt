COMANDOS EXAMEN:

============================================================================================================================================================================================


	Para conectarse a la RPI4:
		ssh lse@lse-pi4-04.local

		password: lse	


Comando para subir carpeta: sube archivos de la pc a la RPI, queda en el home de LSE, por eso el ":"  HACERLO DESDE AFUERA, DIRECTAMENTE EN CMD

  (((OJO! Actualizar la carpeta con la carpeta de Git)))

		scp -r "C:\Users\camig\Desktop\Facu\EGB_BERNAL_git" lse@lse-pi4-04.local:

		scp -r "C:\Users\camig\Desktop\Facu\TDIII\TDIII\EGB_BERNAL" lse@lse-pi4-04.local:


Para cargar el overlay, dentro de la RPi4: 

		dtc -@ -I dts -O dtb -o esp32-link.dtbo esp32-link-pi4-overlay.dts	//compila el dts (texto) a dto (binario)

		sudo dtoverlay -d . esp32-link						//Aplica el overlay "en caliente"
		


Para verificar: Verifica que el nodo quedó en el árbol en vivo. Si no devuelve nada, el overlay no se aplicó.

		find /sys/firmware/devicetree/base -name esp32-link

		me devuevle /sys/firmware/devicetree/base/soc/serial@7e201600/esp32-link


Para ejecutar:

	make					//compila el módulo de kernel

	sudo insmod build/esp32_link.ko 	//inserta el módulo

	sudo ./PID_CTL

Si me tira: 

make
make[1]: Entering directory '/usr/src/linux-headers-6.18.34+rpt-rpi-v8'
make[2]: Entering directory '/home/lse/EGB_BERNAL/build'
  CC [M]  esp32_link.o
  MODPOST Module.symvers
  CC [M]  esp32_link.mod.o
  CC [M]  .module-common.o
  LD [M]  esp32_link.ko
make[2]: Leaving directory '/home/lse/EGB_BERNAL/build'
make[1]: Leaving directory '/usr/src/linux-headers-6.18.34+rpt-rpi-v8'
gcc -Wall -pthread -o PID_CTL     PID_CTL    .c
gcc: fatal error: input file ‘PID_CTL’ is the same as output file
compilation terminated.
make: *** [Makefile:27: ctl] Error 1

Hago:

	sed -i 's/[ \t]*$//' Makefile     //BORRA espacios al final de todas las líneas.

	make
	sudo insmod build/esp32_link.ko


	Si me tira:       insmod: ERROR: could not insert module build/esp32_link.ko: File exists

	Es que esp32 link esta cargado, pero no es mi versión. Hago:
		lsmod | grep esp32
		ls -l /dev/esp32link
	Si aparece esp32_link: ya está cargado, pero es la versión anterior. Para cargar la recién compilada, primero descargalo:


	sudo rmmod esp32_link
	sudo insmod build/esp32_link.ko


Verificar nodo:

	ls -l /dev/esp32link	//Verifica que el dispositivo existe. Tiene que empezar con c (carácter). 
				//Si empieza con -, es un archivo común y hay que borrarlo con sudo rm -f /dev/esp32link y recargar el módulo.



============================================================================================================================================================================================

Para borrar carpeta 
		rm -r EGB_BERNAL/


Para limpiar:

		make clean 


============================================================================================================================================================================================

Para ejecutar el programa PID_CTL.c:

	gcc -Wall -pthread -o pid_ctl PID_CTL.c	//Compila el programa en C: 
						//-Wall 	muestra todos los warnings, 
						//-pthread 	enlaza la librería de hilos (usa un himdlo monitor).habilita la librería de hilos POSIX
						//-o pid_ctl 	nombre del archivo de salida.
						// PID_CTL.cel 	archivo fuente a compilar. Busca esp32_link.h en la misma carpeta

	sudo ./pid_ctl				//Lo ejecuta como root
						// ./pid_ctl ejecuta el archivo que está en la carpeta actua
					

============================================================================================================================================================================================


esp32-link-pi4-overlay.dts			CREO QUE YA NO HAY QUE MODIFICAR NADA	
makefile 					CREO QUE YA NO HAY QUE MODIFICAR NADA

esp32_link.c					CREO QUE YA NO HAY QUE MODIFICAR NADA
esp32_link.h					CREO QUE YA NO HAY QUE MODIFICAR NADA

PID_CTL						CREO QUE YA NO HAY QUE MODIFICAR NADA

============================================================================================================================================================================================	
CONEXIONADO FISICO:


GND RPI4 (pin 39)		-	GND del ESP32-S3 

GPIO4-TXD3 RPI4	(pin 7)		-	RX del ESP32-S3 

GPIO5-RXD3 RPI4 (pin 29)	-	TX del ESP32-S3


30/11/2026
