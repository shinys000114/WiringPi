/*----------------------------------------------------------------------------*/
/*

	WiringPi Library for ODROIDs

 */
/*----------------------------------------------------------------------------*/
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include <stdio.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdlib.h>
#include <ctype.h>
#include <poll.h>
#include <unistd.h>
#include <errno.h>
#include <string.h>
#include <time.h>
#include <fcntl.h>
#include <pthread.h>
#include <sys/time.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <sys/ioctl.h>
#include <sys/utsname.h>
#include <sys/types.h>
#include <asm/ioctl.h>

/*----------------------------------------------------------------------------*/
#include "softPwm.h"
#include "softTone.h"

/*----------------------------------------------------------------------------*/
#include "wiringPi.h"
#include "../version.h"

/*----------------------------------------------------------------------------*/
#include "odroidc1.h"
#include "odroidc2.h"
#include "odroidxu3.h"
#include "odroidn1.h"
#include "odroidn2.h"
#include "odroidc4.h"
#include "odroidm1.h"
#include "odroidm2.h"
#include "odroidc5.h"

/*----------------------------------------------------------------------------*/
// Const string define
/*----------------------------------------------------------------------------*/
const char *piModelNames [16] =
{
	// These names must be full name of the board.
	// And, the model name on the target board has to be a part of an item of the array.
	// e.g, ODROID-C or ODROID-XU3/4 may not be used for recognizing a board.
	"Unknown",
	"ODROID-C1/C1+",
	"ODROID-C2",
	"ODROID-XU3/XU4",
	"ODROID-N1",
	"ODROID-N2/N2Plus/N2L",
	"ODROID-C4",
	"ODROID-HC4",
	"ODROID-M1",
	"ODROID-M1S",
	"ODROID-M2",
	"ODROID-C5",
};

const char *piRevisionNames [16] =
{
	"00",
	"01",
	"02",
	"03",
	"04",
	"05",
	"06",
	"07",
	"08",
	"09",
	"10",
	"11",
	"12",
	"13",
	"14",
	"15",
} ;

const char *piMakerNames [16] =
{
	"Unknown",	// 0
	"AMLogic",	// 1
	"Samsung",	// 2
	"Rockchip",	// 3
	"Unknown04",	// 4
	"Unknown05",	// 5
	"Unknown06",	// 6
	"Unknown07",	// 7
	"Unknown08",	// 8
	"Unknown09",	// 9
	"Unknown10",	// 10
	"Unknown11",	// 11
	"Unknown12",	// 12
	"Unknown13",	// 13
	"Unknown14",	// 14
	"Unknown15",	// 15
} ;

const int piMemorySize [8] =
{
	256,		//	 0
	512,		//	 1
	1024,		//	 2
	2048,		//	 3
	4096,		//	 4
	8192,		//	 5
	0,		//	 6
	0,		//	 7
} ;

/*----------------------------------------------------------------------------*/
// Misc
static pthread_mutex_t pinMutex ;

/*----------------------------------------------------------------------------*/
#ifdef __ANDROID__
int pthread_cancel(pthread_t h) {
    return pthread_kill(h, 0);
}
#endif /* __ANDROID__ */

/*----------------------------------------------------------------------------*/

// Debugging & Return codes
int wiringPiDebug       = FALSE ;
int wiringPiReturnCodes = FALSE ;
int wiringPiSetuped     = FALSE ;

// ODROID Wiring Library
struct libodroid	libwiring;

// Current kernel version
struct kernelVersionStruct *kernelVersion = &(struct kernelVersionStruct) {
	.major = 0,
	.minor = 0,
	.revision = 0,
	.release = ""
};

/*----------------------------------------------------------------------------*/
//
// Return true/false if the supplied module is loaded
//
/*----------------------------------------------------------------------------*/
int moduleLoaded (char *modName)
{
	int len   = strlen (modName) ;
	int found = FALSE ;
	FILE *fd = fopen ("/proc/modules", "r") ;
	char line [80] ;

	if (fd == NULL) {
		fprintf (stderr, "gpio: Unable to check /proc/modules: %s\n",
			strerror (errno)) ;
		exit (1) ;
	}

	while (fgets (line, 80, fd) != NULL) {
		if (strncmp (line, modName, len) != 0)
			continue ;

		found = TRUE ;
		break ;
	}
	fclose (fd) ;

	return found ;
}

/*----------------------------------------------------------------------------*/
//
// ODROID System Message function
//
/*----------------------------------------------------------------------------*/
int msg (int type, const char *message, ...)
{
	va_list argp;
	char buffer [1024];

	va_start (argp, message) ;
	vsnprintf (buffer, 1023, message, argp);
	va_end (argp) ;

	fprintf (stderr, "%s : %s", type == MSG_WARN ? "warn" : "err", buffer) ;

	if (type != MSG_WARN)
		exit (EXIT_FAILURE) ;
	return 0 ;
}

/*----------------------------------------------------------------------------*/
static void warn_msg(const char *func)
{
	msg(MSG_WARN, "(%s) : This function is not supported by ODROID Board.\n", func);
}

/*----------------------------------------------------------------------------*/
/*----------------------------------------------------------------------------*/
/*
 * wiringPiFailure:
 *	Fail. Or not.
 */
/*----------------------------------------------------------------------------*/
int wiringPiFailure (int fatal, const char *message, ...)
{
	va_list argp ;
	char buffer [1024] ;

	if (!fatal && wiringPiReturnCodes)
		return -1 ;

	va_start (argp, message) ;
	vsnprintf (buffer, 1023, message, argp) ;
	va_end (argp) ;

	fprintf (stderr, "%s", buffer);

	/* the error is returned to the caller instead of exit() */
	return -1 ;
}

/*----------------------------------------------------------------------------*/
/*
 * setupCheck
 *	Another sanity check because some users forget to call the setup
 *	function. Mosty because they need feeding C drip by drip )-:
 */
/*----------------------------------------------------------------------------*/
void setupCheck(const char *fName)
{
	if (!wiringPiSetuped) {
		fprintf (stderr, "%s: You have not called one of the wiringPiSetup\n"
		"  functions, so I'm aborting your program before it crashes anyway.\n", fName) ;
		exit (EXIT_FAILURE) ;
	}
}

/*----------------------------------------------------------------------------*/
/*
 * usingGpiomemCheck: setUsingGpiomem:
 *	See if we're using the /dev/gpiomem interface, if-so then some operations
 *	can't be done and will crash the Pi.
 */
/*----------------------------------------------------------------------------*/
void usingGpiomemCheck(const char *what)
{
	if (libwiring.usingGpiomem) {
		fprintf (stderr, "%s: Unable to do this when using /dev/gpiomem. Try sudo?\n", what) ;
		exit (EXIT_FAILURE) ;
	}
}

void setUsingGpiomem(const unsigned int value)
{
	libwiring.usingGpiomem = value;
}

/*----------------------------------------------------------------------------*/
/*
 * input data to sys node.
 */
/*----------------------------------------------------------------------------*/
int inputToSysNode (const char* sysPath, const char* node, char* data) {
	char dest[(BLOCK_SIZE * 2)];
	FILE *fd;

	memset(dest, 0, sizeof(dest));

	sprintf(dest, "%s/%s", sysPath, node);

	if((fd = fopen(dest, "w")) == NULL) {
		fprintf(stderr, "sys: Unable to open %s: %s\n",
				dest, strerror (errno));
		return -errno;
	}
	/* sysfs reports a rejected value when the buffer is written out */
	if (fprintf(fd, "%s\n", data) < 0 || fflush(fd) == EOF) {
		int err = errno;

		fclose(fd);
		return -err;
	}
	if (fclose(fd) == EOF)
		return -errno;

	return 0;
}

/*----------------------------------------------------------------------------*/
/*
 * setKernelVersion:
 *	It sets current operating kernel version to the global struct variable.
 */
/*----------------------------------------------------------------------------*/
void setKernelVersion() {
	struct utsname uname_buf;

	char* buf;
	char* delimiter = ".";
	int i;

	int kernelNumbers[3] = { 0, };

	uname(&uname_buf);
	snprintf(kernelVersion->release, sizeof(kernelVersion->release),
		"%s", uname_buf.release);

	buf = strtok(uname_buf.release, delimiter);
	for (i = 0; i < 2; i++) {
		switch (i) {
		case 0:
			kernelNumbers[i] = buf ? atoi(buf) : 0;
			buf = strtok(NULL, delimiter);
		break;
		case 1:
			kernelNumbers[i] = buf ? atoi(buf) : 0;
			buf = strtok(NULL, "\n");
		break;
		}
	}

	/* "147-rtk", "337" or "0-18-arm64": atoi() stops at the first non-digit */
	kernelNumbers[2] = (buf && isdigit((unsigned char)buf[0])) ? atoi(buf) : 0;

	kernelVersion->major = kernelNumbers[0];
	kernelVersion->minor = kernelNumbers[1];
	kernelVersion->revision = kernelNumbers[2];
}

/*----------------------------------------------------------------------------*/
/*
 * cmpKernelVersion:
 *	It compares kernel version between the current one and the passed in
 *	numbers. If the current one is bigger than the arguments, it returns
 *	true, or it returns false.
 */
/*----------------------------------------------------------------------------*/
char cmpKernelVersion(int num, ...) {
	va_list valist;
	int versionCompareTo[3] = { 0, };
	int i;
	char ret = FALSE;

	if (num < KERN_NUM_TO_MAJOR || num > KERN_NUM_TO_REVISION)
		msg(MSG_ERR, "%s: Unknown fixed argument %d. \n", __func__, num);

	va_start(valist, num);

	for (i = 0; i < num; i++) {
		versionCompareTo[i] = va_arg(valist, int);
	}

	switch (num) {
	case KERN_NUM_TO_MAJOR:
		if (kernelVersion->major >= versionCompareTo[0])
			ret = TRUE;
	break;
	case KERN_NUM_TO_MINOR:
		if (kernelVersion->major > versionCompareTo[0] ||
		    (kernelVersion->major == versionCompareTo[0] &&
		     kernelVersion->minor >= versionCompareTo[1]))
			ret = TRUE;
	break;
	case KERN_NUM_TO_REVISION:
		if (kernelVersion->major > versionCompareTo[0] ||
		    (kernelVersion->major == versionCompareTo[0] &&
		     (kernelVersion->minor > versionCompareTo[1] ||
		      (kernelVersion->minor == versionCompareTo[1] &&
		       kernelVersion->revision >= versionCompareTo[2]))))
			ret = TRUE;
	break;
	default:
		msg(MSG_ERR, "%s: Unknown fixed argument %d. \n", __func__, num);
	break;
	}

	va_end(valist);
	return ret;
}

/*----------------------------------------------------------------------------*/
int getModelFromCpuinfo(char *line, FILE *cpuFd) {
	char *model;

	if ((cpuFd = fopen("/proc/cpuinfo", "r")) != NULL) {
		while (fgets(line, 120, cpuFd) != NULL) {
			if (strncmp(line, "Hardware", 8) == 0)
				break;
		}
		fclose(cpuFd);

		if (!(strncmp(line, "Hardware", 8) != 0)) {
			if (wiringPiDebug)
				printf("piGpioLayout: %s: Hardware: %s\n", __func__, line);

			model = strcasestr(line, "odroid");
			if (!model)
				return -1;

			memmove(line, model, strlen(model) + 1);
			return 0;
		}
	}

	return -1;
}

/*----------------------------------------------------------------------------*/
int getModelFromDt(char *line, FILE *dtFd) {
	char *model;

	if ((dtFd = fopen("/proc/device-tree/model", "r")) != NULL) {
		char *got = fgets(line, 120, dtFd);

		fclose(dtFd);
		if (got == NULL)
			return -1;

		if (wiringPiDebug)
			printf("piGpioLayout: %s: Hardware: %s\n", __func__, line);

		model = strcasestr(line, "odroid");
		if (!model)
			return -1;

		memmove(line, model, strlen(model) + 1);
		return 0;
	}

	return -1;
}

/*----------------------------------------------------------------------------*/
int piGpioLayout (void) {
	FILE *cpuFd = NULL, *dtFd = NULL;
	char line[120] = "";
	char *model, *modelCodename, *buf, *seps = "\t\n\v\f\r ";
	int sizeOfAssignedModelNames = 0;
	int i;

	if (getModelFromDt(line, dtFd) != 0 && getModelFromCpuinfo(line, cpuFd) != 0) {
		wiringPiFailure(WPI_FATAL, "** This board is not an Odroid **");
		libwiring.model = MODEL_UNKNOWN;
		goto model_done;
	}

	for (i = 1; i < (int)(sizeof(piModelNames) / sizeof(char*)); i++) {
		if (piModelNames[i] == NULL) {
			sizeOfAssignedModelNames = i - 1;
			break;
		}
	}

	i = strlen(line) - 1;
	while (i >= 0 && strchr(seps, line[i]) != NULL) {
		line[i] = '\0';
		i--;
	}

	buf = strchr(line, '-');
	modelCodename = buf != NULL ? buf : strchr(line, ' ');
	if (modelCodename == NULL) {
		if (strcmp(line, "ODROIDC") == 0) {
			// Compatibility for Odroid-C series that are not having proper model name
			libwiring.model = MODEL_ODROID_C1;
		} else {
			wiringPiFailure(WPI_FATAL, "** Model string on this board is not well formatted **");
		}
	} else {
		modelCodename++;

		libwiring.model = 0;
		for (i = 1; i <= sizeOfAssignedModelNames; i++) {
			model = strstr(piModelNames[i], "-");

			if (strcasestr(model, modelCodename) != NULL) {
				libwiring.model = i;
				break;
			}
		}
	}

model_done:
	switch (libwiring.model) {
		case MODEL_ODROID_C1:
			libwiring.maker = MAKER_AMLOGIC;
			libwiring.mem = 2;
			libwiring.rev = 1;
			break;
		case MODEL_ODROID_C2:
			libwiring.maker = MAKER_AMLOGIC;
			libwiring.mem = 3;
			{
				int fd = 0;
				char buf[8] = { 0, };
				ssize_t n;

				if ((fd = open("/sys/class/odroid/boardrev", O_RDONLY)) < 0) {
					printf ("ERROR : file not found.(boardrev)\n");
					libwiring.rev = 1;
				} else {
					if ((n = read(fd, buf, sizeof(buf) - 1)) < 0) {
						fprintf(stderr, "Unable to read from the file descriptor: %s \n", strerror(errno));
					}
					close(fd);
					libwiring.rev = (n > 0) ? atoi(buf) + 1 : 1;
				}
			}
			break;
		case MODEL_ODROID_XU3:
			libwiring.maker = MAKER_SAMSUNG;
			libwiring.mem = 3;
			libwiring.rev = 1;
			break;
		case MODEL_ODROID_N1:
			libwiring.maker = MAKER_ROCKCHIP;
			libwiring.mem = 4;
			libwiring.rev = 1;
			break;
		case MODEL_ODROID_N2:
			libwiring.maker = MAKER_AMLOGIC;
			libwiring.mem = 4;
			libwiring.rev = 1;
			break;
		case MODEL_ODROID_C4:
			libwiring.maker = MAKER_AMLOGIC;
			libwiring.mem = 4;
			libwiring.rev = 1;
			break;
		case MODEL_ODROID_HC4:
			libwiring.maker = MAKER_AMLOGIC;
			libwiring.mem = 4;
			libwiring.rev = 1;
			break;
		case MODEL_ODROID_M1:
			libwiring.maker = MAKER_ROCKCHIP;
			libwiring.mem = 5;
			libwiring.rev = 1;
			break;
		case MODEL_ODROID_M1S:
			libwiring.maker = MAKER_ROCKCHIP;
			libwiring.mem = 5;
			libwiring.rev = 1;
			break;
		case MODEL_ODROID_M2:
			libwiring.maker = MAKER_ROCKCHIP;
			libwiring.mem = 5;
			libwiring.rev = 1;
			break;
		case MODEL_ODROID_C5:
			libwiring.maker = MAKER_AMLOGIC;
			libwiring.mem = 4;
			libwiring.rev = 1;
		break;
		case MODEL_UNKNOWN:
		default:
			libwiring.model = MAKER_UNKNOWN;
			libwiring.maker = MAKER_UNKNOWN;
			libwiring.mem = 0;
			libwiring.rev = 0;
	}

	if (wiringPiDebug)
		printf("BoardRev: Returning revision: %d\n", libwiring.rev);

	setKernelVersion();
	return libwiring.rev;
}

/*----------------------------------------------------------------------------*/
/*
 * piBoardId:
 *	Return the real details of the board we have.
 *
 *  000a - Model ODROID C0/C1/C1+, Rev 1.0, 1024M, Hardkernel
 *  added :
 *  0100 - Model ODROID XU3/4, Rev 1.0, 2048M, Hardkernel
 *  added :
 *  02xx - Model ODROID C2, 2048M, Hardkernel
 *         Rev 1.0 : /sys/class/odroid/boardrev value is 0 (Dev board)
 *         Rev 1.1 : /sys/class/odroid/boardrev value is 1 (Mass board)
 *  03xx - Model ODROID N1, 4096M, Hardkernel
 *  04xx - Model ODROID N2, 4096M, Hardkernel
 *  05xx - Model ODROID C4/HC4, 4096M, Hardkernel
 *  06xx - Model ODROID M1, 8192M, Hardkernel
 */
/*----------------------------------------------------------------------------*/
void piBoardId (int *model, int *rev, int *mem, int *maker, int *warranty)
{
	// Call this first to make sure all's OK. Don't care about the result.
	(void)piGpioLayout () ;

	*model	= libwiring.model;
	*maker	= libwiring.maker;
	*rev	= libwiring.rev;
	*mem	= libwiring.mem;
	*warranty = 1;
}

/*----------------------------------------------------------------------------*/
/*
 * wpiPinToGpio:
 *	Translate a wiringPi Pin number to native GPIO pin number.
 *	Provided for external support.
 */
/*----------------------------------------------------------------------------*/
int wpiPinToGpio (int wpiPin)
{
	setupCheck(__func__);

	if (libwiring.getModeToGpio)
		return	libwiring.getModeToGpio(MODE_PINS, wpiPin);

	return	-1;
}

/*----------------------------------------------------------------------------*/
/*
 * physPinToGpio:
 *	Translate a physical Pin number to native GPIO pin number.
 *	Provided for external support.
 */
/*----------------------------------------------------------------------------*/
int physPinToGpio (int physPin)
{
	setupCheck(__func__);

	if (libwiring.getModeToGpio)
		return	libwiring.getModeToGpio(MODE_PHYS, physPin);

	return	-1;
}

/*----------------------------------------------------------------------------*/
/*
 * setDrive:
 *	Set the pin driver value
 */
/*----------------------------------------------------------------------------*/
void setDrive (int pin, int value)
{
	setupCheck(__func__);

	if (libwiring.setDrive)
		if (libwiring.setDrive(pin, value) < 0)
			msg(MSG_WARN, "%s: Not available for pin %d. \n", __func__, pin);
}

/*----------------------------------------------------------------------------*/
/*
 * getDrive:
 *	Get the pin driver value
 */
/*----------------------------------------------------------------------------*/
int getDrive (int pin)
{
	setupCheck(__func__);

	if (libwiring.getDrive)
		return	libwiring.getDrive(pin);

	return	-1;
}

/*----------------------------------------------------------------------------*/
/*
 * getAlt:
 *	Returns the ALT bits for a given port. Only really of-use
 *	for the gpio readall command (I think)
 */
/*----------------------------------------------------------------------------*/
int getAlt (int pin)
{
	setupCheck(__func__);

	if (libwiring.getAlt)
		return	libwiring.getAlt(pin);

	return	-1;
}

/*----------------------------------------------------------------------------*/
/*
 * pwmSetRange:
 *	Set the PWM range register. We set both range registers to the same
 *	value. If you want different in your own code, then write your own.
 */
/*----------------------------------------------------------------------------*/
void pwmSetRange (unsigned int range)
{
	setupCheck(__func__);

	if (libwiring.pwmSetRange) {
		libwiring.pwmSetRange(range);
	} else {
		warn_msg(__func__);
	}
}

/*----------------------------------------------------------------------------*/
/*
 * pwmSetClock:
 *	Set/Change the PWM clock. Originally my code, but changed
 *	(for the better!) by Chris Hall, <chris@kchall.plus.com>
 *	after further study of the manual and testing with a 'scope
 */
/*----------------------------------------------------------------------------*/
void pwmSetClock (int divisor)
{
	setupCheck(__func__);

	if (divisor < 1) {
		msg(MSG_WARN, "%s: invalid divisor %d\n", __func__, divisor);
		return;
	}

	if (libwiring.pwmSetClock) {
		libwiring.pwmSetClock(divisor);
	} else {
		warn_msg(__func__);
	}
}

/*----------------------------------------------------------------------------*/
/*
 * getPUPD:
 *	Returns the PU/PD bits for a given port. Only really of-use
 *	for the gpio readall command (I think)
 */
/*----------------------------------------------------------------------------*/
int getPUPD (int pin)
{
	setupCheck(__func__);

	if (libwiring.getPUPD)
		return	libwiring.getPUPD(pin);

	return	-1;
}

/*----------------------------------------------------------------------------*/
/*
 * Core Functions
 */
/*----------------------------------------------------------------------------*/
void pinMode (int pin, int mode)
{
	setupCheck(__func__);

	if (libwiring.pinMode)
		if (libwiring.pinMode(pin, mode) < 0)
			msg(MSG_WARN, "%s: Not available for pin %d. \n", __func__, pin);

}

/*----------------------------------------------------------------------------*/
void pullUpDnControl (int pin, int pud)
{
	setupCheck(__func__);

	if (libwiring.pullUpDnControl)
		if (libwiring.pullUpDnControl(pin, pud) < 0)
			msg(MSG_WARN, "%s: Not available for pin %d. \n", __func__, pin);
}

/*----------------------------------------------------------------------------*/
int digitalRead (int pin)
{
	setupCheck(__func__);

	if (libwiring.digitalRead)
		return	libwiring.digitalRead(pin);

	return	-1;
}

/*----------------------------------------------------------------------------*/
void digitalWrite (int pin, int value)
{
	setupCheck(__func__);

	if (libwiring.digitalWrite)
		if (libwiring.digitalWrite(pin, value) < 0)
			msg(MSG_WARN, "%s: Not available for pin %d. \n", __func__, pin);
}

/*----------------------------------------------------------------------------*/
void pwmWrite(int pin, int value)
{
	setupCheck(__func__);

	if (libwiring.pwmWrite) {
		if (libwiring.pwmWrite(pin, value) < 0)
			msg(MSG_WARN, "%s: Not available for pin %d. \n", __func__, pin);
	} else {
		warn_msg(__func__);
	}
}

/*----------------------------------------------------------------------------*/
int analogRead (int pin)
{
	setupCheck(__func__);

	if (libwiring.analogRead)
		return	libwiring.analogRead(pin);

	return	-1;
}

/*----------------------------------------------------------------------------*/
void digitalWriteByte (const int value)
{
	setupCheck(__func__);

	if (libwiring.digitalWriteByte)
		if (libwiring.digitalWriteByte(value) < 0)
			msg(MSG_WARN, "%s: Not available. \n", __func__);
}

/*----------------------------------------------------------------------------*/
unsigned int digitalReadByte (void)
{
	setupCheck(__func__);

	if (libwiring.digitalReadByte)
		return	libwiring.digitalReadByte();

	return	-1;
}

/*----------------------------------------------------------------------------*/
/*
 * sysfs interrupts:
 *	one thread per pin polls /sys/class/gpio/gpioN/value. The callbacks run
 *	one at a time with pinMutex held and thread cancellation disabled, so a
 *	thread is only cancelled while it waits in poll().
 */
/*----------------------------------------------------------------------------*/
static __thread int isrCallbackRunning;	/* this thread runs a callback, pinMutex held */

/* index into sysFds/isrFunctions/isrThreadIds for a native gpio, or -1 */
static int isrPinIndex (int gpio)
{
	int idx;

	if (gpio < 0)
		return -1;
	idx = PIN_NUM_CALC_SYSFD(gpio);

	return (idx >= 0 && idx < 256) ? idx : -1;
}

/* pinMutex is already held when called from a callback */
static void isrLock (void)
{
	if (!isrCallbackRunning)
		pthread_mutex_lock (&pinMutex) ;
}

static void isrUnlock (void)
{
	if (!isrCallbackRunning)
		pthread_mutex_unlock (&pinMutex) ;
}

/*
 * isrStop:
 *	Stop the interrupt thread of a pin (isrLock held). From a callback the
 *	thread is detached (it can be the caller itself, or wait for pinMutex),
 *	otherwise the lock is dropped and the thread joined.
 */
static int isrStop (int idx)
{
	pthread_t threadId = libwiring.isrThreadIds[idx];

	if (!threadId)
		return -1;

	libwiring.isrFunctions[idx] = NULL;
	libwiring.isrThreadIds[idx] = 0;
	pthread_cancel (threadId) ;

#ifndef __ANDROID__
	if (!isrCallbackRunning) {
		isrUnlock () ;
		pthread_join (threadId, NULL) ;
		isrLock () ;
		return 0;
	}
#endif
	/* no pthread_cancel on Android: the thread ends at its next edge */
	pthread_detach (threadId) ;
	return 0;
}

/*----------------------------------------------------------------------------*/
static int sysfsWaitForInterrupt (int gpio, int mS)
{
	int fd, x, idx;
	uint8_t c;
	struct pollfd polls;

	if ((idx = isrPinIndex(gpio)) < 0 || (fd = libwiring.sysFds[idx]) == -1)
		return	-2;

	// Setup poll structure
	polls.fd     = fd ;
	polls.events = POLLPRI | POLLERR ;

	// Wait for it ...
	x = poll (&polls, 1, mS) ;

	// If no error, do a dummy read to clear the interrupt
	//	A one character read appars to be enough.
	if (x > 0) {
		lseek (fd, 0, SEEK_SET) ;	// Rewind
		if (read (fd, &c, 1) < 0) {	// Read & clear
			fprintf(stderr, "Unable to read from the file descriptor: %s \n", strerror(errno));
		}
	}
	return x ;
}

/*----------------------------------------------------------------------------*/
int waitForInterrupt (int pin, int mS)
{
	/* the sysfs nodes are kept by native gpio number */
	if (libwiring.mode == MODE_PINS || libwiring.mode == MODE_PHYS) {
		if (pin < 0 || pin > 63 || !libwiring.getModeToGpio)
			return	-2;
		if ((pin = libwiring.getModeToGpio(libwiring.mode, pin)) < 0)
			return	-2;
	}

	return sysfsWaitForInterrupt (pin, mS);
}

/*----------------------------------------------------------------------------*/
static void *interruptHandler (void *arg)
{
	int myPin, idx ;
#ifndef __ANDROID__
	int oldState ;
#endif

	(void)piHiPri (55) ;	// Only effective if we run as root

	myPin   = *((int *) arg);
	free(arg);
	idx = isrPinIndex(myPin);

	for (;;)
		if (sysfsWaitForInterrupt (myPin, -1) > 0) {
			pthread_mutex_lock (&pinMutex) ;
#ifndef __ANDROID__
			pthread_setcancelstate (PTHREAD_CANCEL_DISABLE, &oldState) ;
#endif
			/* cancelled or replaced by a new wiringPiISR() */
			if (libwiring.isrFunctions[idx] == NULL ||
			    !pthread_equal (libwiring.isrThreadIds[idx], pthread_self ())) {
#ifndef __ANDROID__
				pthread_setcancelstate (oldState, NULL) ;
#endif
				pthread_mutex_unlock (&pinMutex) ;
				break;
			}
			isrCallbackRunning = TRUE;
			libwiring.isrFunctions [idx] () ;
			isrCallbackRunning = FALSE;
#ifndef __ANDROID__
			pthread_setcancelstate (oldState, NULL) ;
#endif
			pthread_mutex_unlock (&pinMutex) ;
		}

	return NULL ;
}

/*----------------------------------------------------------------------------*/
int wiringPiISR (int pin, int mode, void (*function)(void))
{
	pthread_t threadId;
	char fName   [64];
	int   count, i, idx;
	char  c;
	int   GpioPin;
	int  *pinNumber;

	if (libwiring.mode == MODE_UNINITIALISED)
		return wiringPiFailure (
			WPI_FATAL,
			"wiringPiISR: wiringPi has not been initialised. " \
			"Unable to continue.\n") ;

	/* the sysfs nodes are kept by native gpio number, as in waitForInterrupt */
	GpioPin = pin;
	if (libwiring.mode == MODE_PINS || libwiring.mode == MODE_PHYS) {
		if (libwiring.getModeToGpio)
			GpioPin = libwiring.getModeToGpio(libwiring.mode, pin);
		else
			return wiringPiFailure (
				WPI_FATAL,
				"%s: getModeToGpio function not initialize!\n",
				__func__);
	}

	if ((idx = isrPinIndex(GpioPin)) < 0)
		return wiringPiFailure (
			WPI_FATAL,
			"wiringPiISR: pin %d is not available\n", pin) ;

	/* a pin has one handler: stop the one already registered */
	isrLock () ;
	(void)isrStop (idx) ;
	isrUnlock () ;

	// Now export the pin and set the right edge
	// We're going to use the gpio program to do this, so it assumes
	// a full installation of wiringPi. It's a bit 'clunky', but it
	// is a way that will work when we're running in "Sys" mode, as
	// a non-root user. (without sudo)
	if (mode != INT_EDGE_SETUP) {
		char temp[64];
		sprintf(temp, "/sys/class/gpio/gpio%d", GpioPin);
		if (access(temp, F_OK) == 0) {
			FILE *unexport;

			/* the unexport removes the node: reopen its value file below */
			if (libwiring.sysFds[idx] != -1) {
				close (libwiring.sysFds[idx]) ;
				libwiring.sysFds[idx] = -1;
			}
			if ((unexport = fopen("/sys/class/gpio/unexport", "w")) == NULL)
				return wiringPiFailure (
					WPI_FATAL,
					"wiringPiISR: unable to open %s: %s\n",
					"/sys/class/gpio/unexport", strerror (errno)) ;
			fprintf (unexport, "%d\n", GpioPin);
			fclose(unexport);
		}

		FILE *export, *direct, *edge;
		int count;

		if ((export = fopen("/sys/class/gpio/export", "w")) == NULL)
			return wiringPiFailure (
				WPI_FATAL,
				"wiringPiISR: unable to open %s: %s\n",
				"/sys/class/gpio/export", strerror (errno)) ;
		fprintf (export, "%d\n", GpioPin) ;
		fclose (export) ;

		char fDirection[64];
		sprintf (fDirection, "/sys/class/gpio/gpio%d/direction", GpioPin) ;
		for(count = 5; count > 0; --count) {
			if((direct = fopen(fDirection, "w")) != NULL)
				break;
			else
				if(count != 1)
					sleep(1);
				else
					return wiringPiFailure (
						WPI_FATAL,
						"wiringPiISR: unable to open %s: %s\n",
						fDirection, strerror (errno)) ;
		}
		fprintf (direct, "in\n") ;
		fclose (direct) ;

		char fEdge[64];
		sprintf (fEdge, "/sys/class/gpio/gpio%d/edge", GpioPin) ;
		for(count = 5; count > 0; --count) {
			if((edge = fopen(fEdge, "w")) != NULL)
				break;
			else
				if(count != 1)
					sleep(1);
				else
					return wiringPiFailure (
						WPI_FATAL,
						"wiringPiISR: unable to open %s: %s\n",
						fEdge, strerror (errno)) ;
		}
		if (mode  == INT_EDGE_FALLING)
			fprintf (edge, "falling\n");
		else if (mode  == INT_EDGE_RISING)
			fprintf (edge, "rising\n");
		else if (mode == INT_EDGE_BOTH)
			fprintf (edge, "both\n");
		else
			fprintf (edge, "none\n");
		/* a rejected edge (e.g. no irq for the line) shows up here */
		if (fclose (edge) != 0)
			return wiringPiFailure (
				WPI_FATAL,
				"wiringPiISR: unable to set %s: %s\n",
				fEdge, strerror (errno)) ;
	}

	// Now pre-open the /sys/class node - but it may already be open if
	//	we are in Sys mode...

	if (libwiring.sysFds [idx] == -1) {
		sprintf (fName, "/sys/class/gpio/gpio%d/value", GpioPin) ;

		if ((libwiring.sysFds [idx] = open (fName, O_RDWR)) < 0)
			return wiringPiFailure (
				WPI_FATAL,
				"wiringPiISR: unable to open %s: %s\n",
				fName, strerror (errno)) ;
	}

	// Clear any initial pending interrupt
	count = 0;
	ioctl (libwiring.sysFds [idx], FIONREAD, &count) ;
	for (i = 0 ; i < count ; ++i)
		if (read(libwiring.sysFds [idx], &c, 1) < 0) {
			fprintf(stderr, "Unable to read from the sysfs GPIO node: %s \n", strerror(errno));
		}

	if ((pinNumber = malloc(sizeof(*pinNumber))) == NULL)
		return wiringPiFailure (
			WPI_FATAL,
			"wiringPiISR: unable to allocate memory: %s\n", strerror (errno)) ;
	*pinNumber = GpioPin ;

	/* the thread looks up its handler under pinMutex: store it first */
	isrLock () ;
	libwiring.isrFunctions [idx] = function ;
	if (pthread_create (&threadId, NULL, interruptHandler, pinNumber) != 0) {
		libwiring.isrFunctions [idx] = NULL ;
		isrUnlock () ;
		free (pinNumber) ;
		return wiringPiFailure (
			WPI_FATAL,
			"wiringPiISR: unable to create the interrupt thread\n") ;
	}
	libwiring.isrThreadIds [idx] = threadId ;
	isrUnlock () ;

	return 0 ;
}

/*----------------------------------------------------------------------------*/
int wiringPiISRCancel(int pin) {
	int GpioPin = -1, idx, ret;

	if (libwiring.mode == MODE_UNINITIALISED)
		return wiringPiFailure (
			WPI_FATAL,
			"wiringPiISRCancel: wiringPi has not been initialised. " \
			"Unable to continue.\n") ;

	/* the sysfs nodes are kept by native gpio number, as in waitForInterrupt */
	GpioPin = pin;
	if (libwiring.mode == MODE_PINS || libwiring.mode == MODE_PHYS) {
		if (libwiring.getModeToGpio)
			GpioPin = libwiring.getModeToGpio(libwiring.mode, pin);
		else
			return wiringPiFailure (
				WPI_FATAL,
				"%s: getModeToGpio function not initialize!\n",
				__func__);
	}

	if ((idx = isrPinIndex(GpioPin)) < 0)
		return wiringPiFailure (
			WPI_FATAL,
			"wiringPiISRCancel: pin %d is not available\n", pin) ;

	isrLock () ;
	ret = isrStop (idx) ;
	isrUnlock () ;

	if (ret < 0)
		msg(MSG_WARN, "wiringPiISRCancel: no interrupt handler on pin %d\n", pin);

	return ret;
}

/*----------------------------------------------------------------------------*/
static void initialiseEpoch (void)
{
#ifdef	OLD_WAY
	struct timeval tv;

	gettimeofday (&tv, NULL) ;
	libwiring.epochMilli = (uint64_t)tv.tv_sec * (uint64_t)1000    +
				(uint64_t)(tv.tv_usec / 1000) ;
	libwiring.epochMicro = (uint64_t)tv.tv_sec * (uint64_t)1000000 +
				(uint64_t)(tv.tv_usec) ;
#else
	struct timespec ts;

	clock_gettime (CLOCK_MONOTONIC_RAW, &ts) ;
	libwiring.epochMilli = (uint64_t)ts.tv_sec * (uint64_t)1000    +
				(uint64_t)(ts.tv_nsec / 1000000L) ;
	libwiring.epochMicro = (uint64_t)ts.tv_sec * (uint64_t)1000000 +
				(uint64_t)(ts.tv_nsec /    1000L) ;
#endif
}

/*----------------------------------------------------------------------------*/
void delay (unsigned int howLong)
{
	struct timespec sleeper, dummy;

	sleeper.tv_sec  = (time_t)(howLong / 1000) ;
	sleeper.tv_nsec = (long)(howLong % 1000) * 1000000 ;

	nanosleep (&sleeper, &dummy) ;
}

/*----------------------------------------------------------------------------*/
void delayMicrosecondsHard (unsigned int howLong)
{
	struct timespec tStart, tNow;
	int64_t target = (int64_t)howLong * 1000;

	/* monotonic: a wall clock step (NTP, date) must not stretch the delay */
	clock_gettime (CLOCK_MONOTONIC, &tStart) ;
	do {
		clock_gettime (CLOCK_MONOTONIC, &tNow) ;
	} while ((int64_t)(tNow.tv_sec - tStart.tv_sec) * 1000000000LL +
		 (tNow.tv_nsec - tStart.tv_nsec) < target) ;
}

/*----------------------------------------------------------------------------*/
void delayMicroseconds (unsigned int howLong)
{
	struct timespec sleeper;
	unsigned int uSecs = howLong % 1000000;
	unsigned int wSecs = howLong / 1000000;

	if (howLong == 0)
		return ;
	else if (howLong < 100)
		delayMicrosecondsHard (howLong);
	else {
		sleeper.tv_sec  = wSecs;
		sleeper.tv_nsec = (long)(uSecs * 1000L);
		nanosleep (&sleeper, NULL);
	}
}

/*----------------------------------------------------------------------------*/
unsigned int millis (void)
{
	uint64_t now;

#ifdef	OLD_WAY
	struct timeval tv;

	gettimeofday (&tv, NULL);
	now = (uint64_t)tv.tv_sec * (uint64_t)1000 +
		(uint64_t)(tv.tv_usec / 1000);
#else
	struct  timespec ts;

	clock_gettime (CLOCK_MONOTONIC_RAW, &ts);
	now = (uint64_t)ts.tv_sec * (uint64_t)1000 +
		(uint64_t)(ts.tv_nsec / 1000000L);
#endif
	return (uint32_t)(now - libwiring.epochMilli);
}

/*----------------------------------------------------------------------------*/
unsigned int micros (void)
{
	uint64_t now;
#ifdef	OLD_WAY
	struct timeval tv;

	gettimeofday (&tv, NULL);
	now = (uint64_t)tv.tv_sec * (uint64_t)1000000 +
		(uint64_t)tv.tv_usec;
#else
	struct timespec ts;

	clock_gettime (CLOCK_MONOTONIC_RAW, &ts) ;
	now = (uint64_t)ts.tv_sec * (uint64_t)1000000 +
		(uint64_t)(ts.tv_nsec / 1000);
#endif
	return (uint32_t)(now - libwiring.epochMicro);
}

/*----------------------------------------------------------------------------*/
//
// Unsupport Function list on ODROIDs
//
/*----------------------------------------------------------------------------*/
static 	void UNU piGpioLayoutOops	(const char UNU *why)	{ warn_msg(__func__); return; }
	void gpioClockSet	(int UNU pin, int UNU freq)	{ warn_msg(__func__); return; }

	/* core unsupport function */
	void pinModeAlt		(int UNU pin, int UNU mode)	{ warn_msg(__func__); return; }
	void analogWrite	(int UNU pin, int UNU value)	{ warn_msg(__func__); return; }
	void pwmToneWrite	(int UNU pin, int UNU freq)	{ warn_msg(__func__); return; }
	void digitalWriteByte2	(const int UNU value)	{ warn_msg(__func__); return; }
	unsigned int digitalReadByte2 (void)		{ warn_msg(__func__); return -1; }

/*----------------------------------------------------------------------------*/
// Extend wiringPi with other pin-based devices and keep track of
//	them in this structure
/*----------------------------------------------------------------------------*/
struct wiringPiNodeStruct *wiringPiNodes = NULL ;

struct wiringPiNodeStruct *wiringPiFindNode (int UNU pin) {	return NULL; }

static		void pinModeDummy		(UNU struct wiringPiNodeStruct *node, UNU int pin, UNU int mode)  { return ; }
static		void pullUpDnControlDummy	(UNU struct wiringPiNodeStruct *node, UNU int pin, UNU int pud)   { return ; }
static	unsigned int UNU digitalRead8Dummy		(UNU struct wiringPiNodeStruct *node, UNU int UNU pin)            { return 0 ; }
static		void UNU digitalWrite8Dummy		(UNU struct wiringPiNodeStruct *node, UNU int pin, UNU int value) { return ; }
static		int  digitalReadDummy		(UNU struct wiringPiNodeStruct *node, UNU int UNU pin)            { return LOW ; }
static		void digitalWriteDummy		(UNU struct wiringPiNodeStruct *node, UNU int pin, UNU int value) { return ; }
static		void pwmWriteDummy		(UNU struct wiringPiNodeStruct *node, UNU int pin, UNU int value) { return ; }
static		int  analogReadDummy		(UNU struct wiringPiNodeStruct *node, UNU int pin)            { return 0 ; }
static		void analogWriteDummy		(UNU struct wiringPiNodeStruct *node, UNU int pin, UNU int value) { return ; }

struct wiringPiNodeStruct *wiringPiNewNode (int pinBase, int numPins)
{
	int	pin ;
	struct wiringPiNodeStruct *node ;

	// Minimum pin base is 64
	if (pinBase < 64)
		(void)wiringPiFailure (WPI_FATAL, "wiringPiNewNode: pinBase of %d is < 64\n", pinBase) ;

	// Check all pins in-case there is overlap:
	for (pin = pinBase ; pin < (pinBase + numPins) ; ++pin)
		if (wiringPiFindNode (pin) != NULL)
			(void)wiringPiFailure (WPI_FATAL, "wiringPiNewNode: Pin %d overlaps with existing definition\n", pin) ;

	node = (struct wiringPiNodeStruct *)calloc (sizeof (struct wiringPiNodeStruct), 1) ;	// calloc zeros
	if (node == NULL)
		msg (MSG_ERR, "wiringPiNewNode: Unable to allocate memory: %s\n", strerror (errno)) ;

	node->pinBase		= pinBase ;
	node->pinMax		= pinBase + numPins - 1 ;
	node->pinMode		= pinModeDummy ;
	node->pullUpDnControl	= pullUpDnControlDummy ;
	node->digitalRead	= digitalReadDummy ;
	//node->digitalRead8	= digitalRead8Dummy ;
	node->digitalWrite	= digitalWriteDummy ;
	//node->digitalWrite8	= digitalWrite8Dummy ;
	node->pwmWrite		= pwmWriteDummy ;
	node->analogRead	= analogReadDummy ;
	node->analogWrite	= analogWriteDummy ;
	node->next		= wiringPiNodes ;
	wiringPiNodes		= node ;

	return node ;
}

/*----------------------------------------------------------------------------*/
void wiringPiVersion (int *major, char **minor)
{
	*major = VERSION_MAJOR ;
	*minor = VERSION_MINOR ;
}

/*----------------------------------------------------------------------------*/
int wiringPiSetup (void)
{
	int i;

	if (wiringPiSetuped)
		return 0;
	wiringPiSetuped = TRUE;

	// libwiring init
	memset(&libwiring, 0x00, sizeof(struct libodroid));
	// sysFds init
	for(i = 0; i < 256; i++)
		libwiring.sysFds[i] = -1;
	// init wiringPi mode
	libwiring.mode = MODE_UNINITIALISED;
	libwiring.usingGpiomem = FALSE;

	if (getenv (ENV_DEBUG) != NULL)
		wiringPiDebug = TRUE;

	if (getenv (ENV_CODES) != NULL)
		wiringPiReturnCodes = TRUE;

	(void)piGpioLayout();

	if (wiringPiDebug) {
		printf ("wiringPi: wiringPiSetup called\n") ;
		printf ("Model Name  : %s\n", piModelNames[libwiring.model]);
		printf ("Model Maker : %s\n", piMakerNames[libwiring.maker]);
		printf ("Model MEM   : %d\n", libwiring.mem);
		printf ("Model REV   : %d\n", libwiring.rev);
	}

	switch (libwiring.model) {
	case MODEL_ODROID_C1:
		init_odroidc1(&libwiring);
	break;
	case MODEL_ODROID_C2:
		init_odroidc2(&libwiring);
	break;
	case MODEL_ODROID_XU3:
		init_odroidxu3(&libwiring);
	break;
	case MODEL_ODROID_N1:
		init_odroidn1(&libwiring);
	break;
	case MODEL_ODROID_N2:
		init_odroidn2(&libwiring);
	break;
	case MODEL_ODROID_C4:
		init_odroidc4(&libwiring);
	break;
	case MODEL_ODROID_HC4:
		init_odroidhc4(&libwiring);
	break;
	case MODEL_ODROID_M1:
		init_odroidm1(&libwiring);
	break;
	case MODEL_ODROID_M1S:
		init_odroidm1s(&libwiring);
	break;
	case MODEL_ODROID_M2:
		init_odroidm2(&libwiring);
	break;
	case MODEL_ODROID_C5:
		init_odroidc5(&libwiring);
	break;
	default:
		return wiringPiFailure (WPI_ALMOST,
			"wiringPiSetup: Unknown model\n");
	}

	initialiseEpoch ();

	libwiring.mode = MODE_PINS;
	return 0;
}

/*----------------------------------------------------------------------------*/
/*
 * wiringPiSetupGpio:
 *	Must be called once at the start of your program execution.
 *
 * GPIO setup: Initialises the system into GPIO Pin mode and uses the
 *	memory mapped hardware directly.
 */
/*----------------------------------------------------------------------------*/
int wiringPiSetupGpio (void)
{
	if (wiringPiSetup () < 0)
		return -1;

	if (wiringPiDebug)
		printf ("wiringPi: wiringPiSetupGpio called\n") ;

	libwiring.mode = MODE_GPIO;
	return 0 ;
}

/*----------------------------------------------------------------------------*/
/*
 * wiringPiSetupPhys:
 *	Must be called once at the start of your program execution.
 *
 * Phys setup: Initialises the system into Physical Pin mode and uses the
 *	memory mapped hardware directly.
 */
/*----------------------------------------------------------------------------*/
int wiringPiSetupPhys (void)
{
	if (wiringPiSetup () < 0)
		return -1;

	if (wiringPiDebug)
		printf ("wiringPi: wiringPiSetupPhys called\n") ;

	libwiring.mode = MODE_PHYS ;
	return 0 ;
}

/*----------------------------------------------------------------------------*/
/*
 * wiringPiSetupSys:
 *	Must be called once at the start of your program execution.
 *
 * Initialisation (again), however this time we are using the /sys/class/gpio
 *	interface to the GPIO systems - slightly slower, but always usable as
 *	a non-root user, assuming the devices are already exported and setup correctly.
 *
 *  -----------------------------------------------------------------------------
 * Applies from "odroid-wiringpi" 3.14.1 and later.
 *
 * [The odroid hardware pwm uses sysnode, but it is separate from it.]
 *	I decided to use the wiringpi service as gpiomem base for odroid,
 *	but the pwm is using sysnode.
 *
 *	In addition, i designed the API in common so that devices such as gpio as well as pwm
 *	can be directly accessed and used by sysnode.
 *
 *	"inputToSysNode" is what it is.
 *
 *	Authored by Steve Jeong <steve@how2flow.net>
 */
/*----------------------------------------------------------------------------*/
int wiringPiSetupSys (void)
{
	int pin ;
	char fName [128] ;

	if (wiringPiSetup () < 0)
		return -1;

	if (wiringPiDebug)
		printf ("wiringPi: wiringPiSetupSys called\n");

	// Open and scan the directory, looking for exported GPIOs, and pre-open
	//	the 'value' interface to speed things up for later

	for (pin = 0 ; pin < 256 ; ++pin)
	{
		if (libwiring.sysFds [pin] != -1)	// already open (wiringPiISR, earlier call)
			continue;

		switch (libwiring.model) {
		case	MODEL_ODROID_N1:
		case	MODEL_ODROID_N2:
		case	MODEL_ODROID_C4:
		case	MODEL_ODROID_HC4:
		case	MODEL_ODROID_C5:
			sprintf (fName, "/sys/class/gpio/gpio%d/value", pin + libwiring.pinBase);
			break;
		default:
			sprintf (fName, "/sys/class/gpio/gpio%d/value", pin);
			break;
		}

		libwiring.sysFds [pin] = open (fName, O_RDWR);
	}

	initialiseEpoch ();

	libwiring.mode = MODE_GPIO_SYS;
	return 0;
}

/*----------------------------------------------------------------------------*/
/*----------------------------------------------------------------------------*/
/*----------------------------------------------------------------------------*/
