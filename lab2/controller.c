#include <stdio.h>
#include <sys/time.h>

#define WHOAMI	"CONTROLLER"

#include "interface.h"

#define TICK_MS   100
#define CHUNK_MS  5
#define START_DELAY_MS 10

static struct input *inputs;
static struct input_interface *ii;
struct timespec t0; //for PRINTF & LOG
int nr_inputs; /*outside bc task selection needs*/

/* ---- task tables from the lab ---- */
static int zadA[] = {1, 2, 3};
static int zadB[] = {4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18};
static int zadC[] = {18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32, 33, 34, 35, 36, 37};
static int *zad[] = {zadA, zadB, zadC};
static int red[]  = {0, 1, -1, 0, 1, -1, 0, 1, 2, -1}; /* one entry per 100 ms tick */
static int ind[]  = {0, 0, 0};
static int MAXTIP[] = {3, 15, 20};

/* ---- scheduler state ---- */
static volatile sig_atomic_t tick_flag = 0;  /* set by the timer handler */
static int in_progress = 0;   /* a task is being processed */
static int cur_task = -1;     /* index of the task in processing */
static int periods_used = 0;  /* periods the current task has consumed */
static long work_done_ms = 0; /* simulated work done for the current task */
static long tick_no = 0;
static long last_extension = -10;  /* tick of the last granted extension */

/* ---- statistics ---- */
static int nr_two_periods = 0;  /* tasks that were granted a second period */
static int nr_unfinished = 0;   /* tasks aborted before finishing */

/* ---- for detecting new requests ---- */
static int *last_req;

static void sigint_handler(int sig __attribute__((unused)))
{
	PRINTF("SIGINT: ending simulation\n");
	ii->simulation_stop = 1;
}

static void tick_handler(int sig __attribute__((unused)))
{
	tick_flag = 1;  /* only set a flag here, the scheduling is done in main */
}

/* Called once per tick, decides what runs next (the lab's obradi_zadatak) */
static void handle_tick(void)
{
	tick_flag = 0;
	tick_no++;
	PRINTF("--- tick %ld ---\n", tick_no);

	if (in_progress) {
		/* first period used up, no extension in the previous 10 periods: allow a second one */
		if (periods_used == 1 && tick_no - last_extension > 10) {
			periods_used = 2;
			last_extension = tick_no;
			nr_two_periods++;
			PRINTF("task %d %s not finished in its first period, granting a second period\n", cur_task, inputs[cur_task].name);
			return;  /* continue cirrent*/
		}
		/* else do next */
		in_progress = 0;
		nr_unfinished++;
		PRINTF("abort %d %s after %d(2) periods, %ld/%d ms done\n",	cur_task, inputs[cur_task].name, periods_used, work_done_ms, inputs[cur_task].C);
	}
	/* if there is a request pending now, use it! */
	for (int i=0; i<nr_inputs; i++){
		if (ii->input[i].request != last_req[i]) {
			int task = i;
			{
				cur_task = task;
				periods_used = 1;
				work_done_ms = 0;
				in_progress = 1;
				clock_gettime(CLOCK_MONOTONIC, &ii->input[cur_task].t_started);

				int pending = ii->input[cur_task].request != ii->input[cur_task].response;
				PRINTF("starting task %d %s (C=%d ms), %s\n", cur_task, inputs[cur_task].name, inputs[cur_task].C, pending ? "request pending" : "no pending request");
			}
			return;
			}
	}

	int slot = red[(tick_no - 1) % 10];
	if (slot == -1) {
		PRINTF("nothing scheduled\n");
		return;
	}

	int task = zad[slot][ind[slot]] - 1;  /* index into inputs[] */
	ind[slot] = (ind[slot] + 1) % MAXTIP[slot];
	PRINTF("Fetched task: %d\n", task);
	if (task >= nr_inputs){
		/*invalid task id, so skip it. task functinos as an interrupt*/
		return;
	}

	{
		cur_task = task;
		periods_used = 1;
		work_done_ms = 0;
		in_progress = 1;
		clock_gettime(CLOCK_MONOTONIC, &ii->input[cur_task].t_started);

		int pending = ii->input[cur_task].request != ii->input[cur_task].response;
		PRINTF("starting task %d %s (C=%d ms), %s\n", cur_task, inputs[cur_task].name, inputs[cur_task].C, pending ? "request pending" : "no pending request");
	}
}

int main(int argc, char** argv)
{
	clock_gettime(CLOCK_MONOTONIC, &t0);

	if(argc == 2){
		nr_inputs = load_inputs(&inputs, argv[1]);
	} else{
		nr_inputs = load_inputs(&inputs, "inputs.txt");
	}

	ii = connect_to_input_interface(nr_inputs, 0);
	if (!ii) {
		PRINTF("ERROR: Controller failed to connect to interface! Is input-simulator started?\n");
		exit(1);
	}
	ii->pid_contr = getpid();

	last_req = malloc(sizeof(int) * nr_inputs);

	struct sigaction act;
	act.sa_handler = sigint_handler;
	sigemptyset(&act.sa_mask);
	act.sa_flags = 0;
	sigaction(SIGINT, &act, NULL);

	pthread_mutex_lock(&ii->lock);
	ii->controller_ready = 1;

	clock_gettime(CLOCK_MONOTONIC, &t0);
	PRINTF("Controller ready\n");

	//wait for input simulator to be ready
	if (ii->input_simulator_ready) {
		if (kill(ii->pid_input, SIGUSR1)) {
			perror("kill error");
			exit(1);
		}
	}
	else {
		pthread_mutex_unlock(&ii->lock);
		sigset_t set;
		sigemptyset(&set);
		sigaddset(&set, SIGUSR1);
		if (pthread_sigmask(SIG_BLOCK, &set, NULL)) {
			perror("pthread_sigmask error");
			exit(1);
		}
		int sig;
		if (sigwait(&set, &sig)) {
			perror("sigwait error");
			exit(1);
		}
		pthread_mutex_lock(&ii->lock);
	}

	clock_gettime(CLOCK_MONOTONIC, &t0);
	PRINTF("Controller starting\n");

	for (int i = 0; i < nr_inputs; i++)
		last_req[i] = ii->input[i].request;

	/* let the input simulators change their inputs before the first tick */
	pthread_mutex_unlock(&ii->lock);
	msleep(START_DELAY_MS);
	pthread_mutex_lock(&ii->lock);

	/* start the periodic tick, every 100 ms */
	struct sigaction ta;
	ta.sa_handler = tick_handler;
	sigemptyset(&ta.sa_mask);
	ta.sa_flags = SA_RESTART;
	sigaction(SIGALRM, &ta, NULL);

	struct itimerval it;
	it.it_value.tv_sec = 0;
	it.it_value.tv_usec = TICK_MS * 1000;
	it.it_interval = it.it_value;
	setitimer(ITIMER_REAL, &it, NULL);

	//main loop
	while (ii->simulation_stop == 0) {
		/* report requests that arrived since the last check */
		for (int i = 0; i < nr_inputs; i++) {
			if (ii->input[i].request != last_req[i]) {
				PRINTF("input signal %d %s, request %d\n", i, inputs[i].name, ii->input[i].request);
			}
		}

		if (tick_flag){
			handle_tick();
			for (int i=0; i<nr_inputs; i++){
				last_req[i] = ii->input[i].request;
			}
		}

		if (in_progress) {
			/* simulate one 5 ms piece of processing, same busy-wait as LAB1 */
			struct timespec end, now;
			clock_gettime(CLOCK_MONOTONIC, &end);
			TIMESPEC_ADD_MS(end, CHUNK_MS);
			pthread_mutex_unlock(&ii->lock);
			do {
				clock_gettime(CLOCK_MONOTONIC, &now);
			} while (TIMESPEC_LE(now, end));
			pthread_mutex_lock(&ii->lock);
			work_done_ms += CHUNK_MS;

			PRINTF("doing task %d %s: %ld/%d ms\n", cur_task, inputs[cur_task].name, work_done_ms, inputs[cur_task].C);

			if (work_done_ms >= inputs[cur_task].C) {
				/* task finished: answer the request if one is pending */
				struct sim_input *s = &ii->input[cur_task];
				if (s->request != s->response) {
					clock_gettime(CLOCK_MONOTONIC, &s->t_resp);
					s->response = s->request;
					PRINTF("finished task %d %s, responded to request %d\n", cur_task, inputs[cur_task].name, s->request);
				} else {
					PRINTF("finished task %d %s, no pending request for this one\n", cur_task, inputs[cur_task].name);
				}
				in_progress = 0;
			}
		} else {
			pthread_mutex_unlock(&ii->lock);
			msleep(10);
			pthread_mutex_lock(&ii->lock);
		}
	}

	/* stop the tick */
	it.it_value.tv_usec = 0;
	it.it_interval.tv_usec = 0;
	setitimer(ITIMER_REAL, &it, NULL);

	PRINTF("Controller ending\n");
	pthread_mutex_unlock(&ii->lock);

	printf("\nController stats:\n");
	printf("ticks=%ld\n", tick_no);
	printf("tasks_with_two_periods=%d\n", nr_two_periods);
	printf("tasks_not_finished=%d\n", nr_unfinished);

	free(last_req);
	return 0;
}

