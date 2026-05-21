#include "Particle.h"
#include "SpringForce.h"
#include "RodConstraint.h"
#include "CircularWireConstraint.h"
#include "HorizontalLineConstraint.h"
#include "imageio.h"
#include "GravityForce.h"
#include "WallForce.h"
#include "Angularspringforce.h"

#include "Force.h"
#include "Constraint.h"
#include "SelfCollisionForce.h"

#include <vector>
#include <stdlib.h>
#include <stdio.h>
#include <GL/glut.h>
#include <math.h>
#include <chrono>

/* macros */

/* external definitions (from solver) */
extern void simulation_step(std::vector<Particle*> pVector, std::vector<Force*> forces, std::vector<Constraint*> constraints,float dt,int integrator);

/* global variables */

static int N;
static float dt, d;
static int dsim;
static int dump_frames;
static int frame_number;
int current_integrator = 0; // 0: Euler, 1: Mid-point, 2: RK4
int current_scene = 0;		//0: Rod, 1: Cloth
extern int g_rod_formulation;

// Timing vars
static long long accumulated_time_us = 0;
static int profiling_step_count = 0;
const int PROFILING_INTERVAL = 10000; // Output average every x simulation steps
static int enable_profiling = 0; // 0: off, 1: on

// static Particle *pList;
static std::vector<Particle*> pVector;

static int win_id;
static int win_x, win_y;
static int mouse_down[3];
static int mouse_release[3];
static int mouse_shiftclick[3];
static int omx, omy, mx, my;
static int hmx, hmy;

//static SpringForce * delete_this_dummy_spring = NULL;
//static RodConstraint * delete_this_dummy_rod = NULL;
//static CircularWireConstraint * delete_this_dummy_wire = NULL;
static std::vector<Force*> forces;
static std::vector<Constraint*> constraints;

static Particle* mouse_particle = NULL;
static SpringForce* mouse_spring = NULL;

/*
----------------------------------------------------------------------
free/clear/allocate simulation data
----------------------------------------------------------------------
*/

static void free_data ( void )
{
	pVector.clear();

	for (int i = 0; i < forces.size(); i++) {
		delete forces[i];
	}
	forces.clear();

	for (int i = 0; i < constraints.size(); i++) {
		delete constraints[i];
	}
	constraints.clear();

}

static void clear_data ( void )
{
	int ii, size = pVector.size();

	for(ii=0; ii<size; ii++){
		pVector[ii]->reset();
	}
}

static void init_system(void)
{

	pVector.clear();
	forces.clear();
	constraints.clear();
	
	if (current_scene == 0) {
		//rod

		const double dist = 0.2;
		const Vec2f center(0.0, 0.0);
		const Vec2f offset(dist, 0.0);

		// Create three particles, attach them to each other, then add a
		// circular wire constraint to the first.

		pVector.push_back(new Particle(center + offset));
		pVector.push_back(new Particle(center + offset + offset));
		pVector.push_back(new Particle(center + offset + offset + offset));
		//pVector.push_back(new Particle(center + offset + offset + offset + offset));

		// You shoud replace these with a vector generalized forces and one of
		// constraints...
		forces.push_back(new SpringForce(pVector[0], pVector[1], dist, 10.0, 1.0));
		forces.push_back(new GravityForce(pVector, Vec2f(0.0, -0.5)));

		constraints.push_back(new RodConstraint(pVector[1], pVector[2], dist));
		constraints.push_back(new CircularWireConstraint(pVector[0], center, dist));
	}
	else if (current_scene == 1) {
		//cloth

		int width = 10;
		int height = 10;
		float dist = 0.1f;
		float start_x = -0.45f;
		float start_y = 0.8f;

		for (int y = 0; y < height; y++) {
			for (int x = 0; x < width; x++) {
				Particle* p = new Particle(Vec2f(start_x + x * dist, start_y - y * dist));
				p->m_Mass = 1.0f;
				pVector.push_back(p);
			}
		}
		for (int x = 0; x < width; x++) {
        pVector[x]->m_PinY = true;
    }

		for (int x = 0; x < width; x++) {
			constraints.push_back(new HorizontalLineConstraint(pVector[x], start_y));
		}

		float ks_struct = 3000.0f;
		float kd_struct = 40.0f; 

		float ks_bend = 500.0f;  
		float kd_bend = 20.0f;

		for (int y = 0; y < height; y++) {
			for (int x = 0; x < width; x++) {
				int index = y * width + x;

				if (x < width - 1) {
					forces.push_back(new SpringForce(pVector[index], pVector[index + 1], dist, ks_struct, kd_struct));
				}
				if (y < height - 1) {
					forces.push_back(new SpringForce(pVector[index], pVector[index + width], dist, ks_struct, kd_struct));
				}

				if (x < width - 1 && y < height - 1) {
					forces.push_back(new SpringForce(pVector[index], pVector[index + width + 1], dist * 1.414f, ks_struct, kd_struct));
				}
				if (x > 0 && y < height - 1) {
					forces.push_back(new SpringForce(pVector[index], pVector[index + width - 1], dist * 1.414f, ks_struct, kd_struct));
				}

				if (x < width - 2) {
					forces.push_back(new SpringForce(pVector[index], pVector[index + 2], dist * 2.0f, ks_bend, kd_bend));
				}
				if (y < height - 2) {
					forces.push_back(new SpringForce(pVector[index], pVector[index + width * 2], dist * 2.0f, ks_bend, kd_bend));
				}
			}
		}

		forces.push_back(new GravityForce(pVector, Vec2f(0.0, -0.5)));
		forces.push_back(new WallForce(pVector, 0.8f, 5000.0f, 50.0f, false));
		forces.push_back(new WallForce(pVector, -0.8f, 5000.0f, 50.0f, true));
		forces.push_back(new SelfCollisionForce(pVector, width, height, 0.08f, 1500.0f, 20.0f));
	}
	else if (current_scene == 2) {
    // ----- Hair simulation -----
    const int   num_segs   = 18;
    const float seg_length = 0.05f;
    const float anchor_x   = 0.0f;
    const float anchor_y   = 0.85f;

    for (int i = 0; i < num_segs; ++i) {
        Particle* p = new Particle(Vec2f(anchor_x + 0.002f * i,
                                         anchor_y  - i * seg_length));
        p->m_Mass = 0.4f;
        pVector.push_back(p);
    }

    // Pin the root particle: huge mass triggers the existing
    // force-and-velocity-zeroing hack in Solver.cpp.
    pVector[0]->m_Mass = 1.0e6f;

    // Axial springs along the strand
    const float ks_axial = 1500.0f;
    const float kd_axial = 8.0f;
    for (int i = 0; i < num_segs - 1; ++i) {
        forces.push_back(new SpringForce(pVector[i], pVector[i + 1],
                                         seg_length, ks_axial, kd_axial));
    }

    // Angular springs at each interior particle (rest angle = pi = straight)
    const double ks_ang = 1.2;
    const double kd_ang = 0.05;
    for (int i = 1; i < num_segs - 1; ++i) {
        forces.push_back(new Angularspringforce(pVector[i - 1],
                                                pVector[i],
                                                pVector[i + 1],
                                                M_PI, ks_ang, kd_ang));
    }

    forces.push_back(new GravityForce(pVector, Vec2f(0.0, -0.8)));

    // Optional: a wall to bounce the tip off of
    forces.push_back(new WallForce(pVector, -0.6f, 5000.0f, 50.0f, true));
}
}

/*
----------------------------------------------------------------------
OpenGL specific drawing routines
----------------------------------------------------------------------
*/

static void pre_display ( void )
{
	glViewport ( 0, 0, win_x, win_y );
	glMatrixMode ( GL_PROJECTION );
	glLoadIdentity ();
	gluOrtho2D ( -1.0, 1.0, -1.0, 1.0 );
	glClearColor ( 0.0f, 0.0f, 0.0f, 1.0f );
	glClear ( GL_COLOR_BUFFER_BIT );
}

static void post_display ( void )
{
	// Write frames if necessary.
	if (dump_frames) {
		const int FRAME_INTERVAL = 4;
		if ((frame_number % FRAME_INTERVAL) == 0) {
			const unsigned int w = glutGet(GLUT_WINDOW_WIDTH);
			const unsigned int h = glutGet(GLUT_WINDOW_HEIGHT);
			unsigned char * buffer = (unsigned char *) malloc(w * h * 4 * sizeof(unsigned char));
			if (!buffer)
				exit(-1);
			// glRasterPos2i(0, 0);
			glReadPixels(0, 0, w, h, GL_RGBA, GL_UNSIGNED_BYTE, buffer);
			static char filename[80];
			sprintf(filename, "../snapshots/img%.5i.png", frame_number / FRAME_INTERVAL);
			printf("Dumped %s.\n", filename);
			saveImageRGBA(filename, buffer, w, h);
			
			free(buffer);
		}
	}
	frame_number++;
	
	glutSwapBuffers ();
}

static void draw_particles ( void )
{
	int size = pVector.size();

	for(int ii=0; ii< size; ii++)
	{
		pVector[ii]->draw();
	}
}

static void draw_forces ( void )
{
	for (int i = 0; i < forces.size(); i++) {
			forces[i]->draw();
	}
}

static void draw_constraints ( void )
{
	for (int i = 0; i < constraints.size(); i++) {
		constraints[i]->draw();
	}
}

/*
----------------------------------------------------------------------
relates mouse movements to particle toy construction
----------------------------------------------------------------------
*/

static void get_from_UI ()
{
	int i, j;
	// int size, flag;
	int hi, hj;
	// float x, y;
	if ( !mouse_down[0] && !mouse_down[2] && !mouse_release[0] 
	&& !mouse_shiftclick[0] && !mouse_shiftclick[2] ) return;

	i = (int)((       mx /(float)win_x)*N);
	j = (int)(((win_y-my)/(float)win_y)*N);

	if ( i<1 || i>N || j<1 || j>N ) return;

	if ( mouse_down[0] ) {

	}

	if ( mouse_down[2] ) {
	}

	hi = (int)((       hmx /(float)win_x)*N);
	hj = (int)(((win_y-hmy)/(float)win_y)*N);

	if( mouse_release[0] ) {
	}

	omx = mx;
	omy = my;
}

static void remap_GUI()
{
	int ii, size = pVector.size();
	for(ii=0; ii<size; ii++)
	{
		pVector[ii]->m_Position[0] = pVector[ii]->m_ConstructPos[0];
		pVector[ii]->m_Position[1] = pVector[ii]->m_ConstructPos[1];
	}
}

/*
----------------------------------------------------------------------
GLUT callback routines
----------------------------------------------------------------------
*/

static void reset_profiler() {
    accumulated_time_us = 0;
    profiling_step_count = 0;
}

static void key_func ( unsigned char key, int x, int y )
{
	switch (key)
	{
	case 'c':
	case 'C':
		clear_data();
		reset_profiler();
		break;

	case 'd':
	case 'D':
		dump_frames = !dump_frames;
		break;

	case 'q':
	case 'Q':
		free_data();
		exit(0);
		break;
	case 'p':
    case 'P':
        enable_profiling = !enable_profiling;
        reset_profiler();
        printf("Performance profiling %s\n", enable_profiling ? "ENABLED" : "DISABLED");
        break;
	case ' ':
		dsim = !dsim;
		reset_profiler();
		break;
	case 'e':
	case 'E':
		current_integrator = 0;
		reset_profiler();
		printf("Integrator switched to: Euler\n");
		break;
	case 'm':
	case 'M':
		current_integrator = 1;
		reset_profiler();
		printf("Integrator switched to: Mid-point\n");
		break;
	case 'r':
	case 'R':
		current_integrator = 2;
		reset_profiler();
		printf("Integrator switched to: Runge-Kutta 4\n");
		break;
	case '+':
		dt *= 1.05f;
		printf("increased time step to %f\n", dt);
		break;
	case '=':
		dt *= 1.20f;
		printf("increased time step to %f\n", dt);
		break;
	case '-':
		dt /= 1.20f;
		printf("decreased time step to %f\n", dt);
		break;
	case '_':
		dt /= 1.05f;
		printf("decreased time step to %f\n", dt);
		break;
	case '1':
		current_scene = 0;
		dsim = 0;
		init_system();
		reset_profiler();
		printf("Scene switched to: Rod & Spring\n");
		break;
	case '2':
		current_scene = 1;
		dsim = 0;
		init_system();
		reset_profiler();
		printf("Scene switched to: Cloth\n");
		break;

	case '3':
		current_scene = 2;
		dsim = 0;
		init_system();
		reset_profiler();
		printf("Scene switched to: Hair\n");
		break;
	case 'i': case 'I':
    current_integrator = 3;
	reset_profiler();
    printf("Integrator switched to: Implicit Euler\n");
    break;
	case 'v':
	case 'V':
		g_rod_formulation = (g_rod_formulation == 1) ? 2 : 1;
		if (g_rod_formulation == 1) {
			printf("Rod Formulation: 1 (Squared Distance)\n");
		}
		else {
			printf("Rod Formulation: 2 (Euclidean Distance)\n");
		}
		break;	
	}
}

static void mouse_func ( int button, int state, int x, int y )
{
	omx = mx = x;
	omy = my = y;

	if (!mouse_down[0]) { hmx = x; hmy = y; }
	if (mouse_down[button]) mouse_release[button] = state == GLUT_UP;
	if (mouse_down[button]) mouse_shiftclick[button] = glutGetModifiers() == GLUT_ACTIVE_SHIFT;
	mouse_down[button] = state == GLUT_DOWN;

	float opengl_x = (x / (float)win_x) * 2.0f - 1.0f;
	float opengl_y = (1.0f - y / (float)win_y) * 2.0f - 1.0f;

	if (button == GLUT_LEFT_BUTTON && state == GLUT_DOWN) {
		float min_dist = 0.15f; 
		int closest_idx = -1;

		for (size_t i = 0; i < pVector.size(); i++) {
			float dx = pVector[i]->m_Position[0] - opengl_x;
			float dy = pVector[i]->m_Position[1] - opengl_y;
			float dist = sqrt(dx * dx + dy * dy);
			if (dist < min_dist) {
				min_dist = dist;
				closest_idx = i;
			}
		}

		if (closest_idx != -1) {
			mouse_particle = new Particle(Vec2f(opengl_x, opengl_y));
			mouse_spring = new SpringForce(mouse_particle, pVector[closest_idx], 0.0, 10000.0, 100.0);
			forces.push_back(mouse_spring);
		}
	}

	if (button == GLUT_LEFT_BUTTON && state == GLUT_UP) {
		if (mouse_spring != NULL) {
			for (size_t i = 0; i < forces.size(); i++) {
				if (forces[i] == mouse_spring) {
					forces.erase(forces.begin() + i);
					break;
				}
			}
			delete mouse_spring;
			mouse_spring = NULL;
			delete mouse_particle;
			mouse_particle = NULL;
		}
	}
}

static void motion_func ( int x, int y )
{
	mx = x;
	my = y;

	if (mouse_particle != NULL) {
		float opengl_x = (x / (float)win_x) * 2.0f - 1.0f;
		float opengl_y = (1.0f - y / (float)win_y) * 2.0f - 1.0f;
		mouse_particle->m_Position = Vec2f(opengl_x, opengl_y);
		mouse_particle->m_Velocity = Vec2f(0.0, 0.0);
		mouse_particle->m_Force = Vec2f(0.0, 0.0);
	}
}

static void reshape_func ( int width, int height )
{
	glutSetWindow ( win_id );
	glutReshapeWindow ( width, height );

	win_x = width;
	win_y = height;
}

static void idle_func ( void )
{
    if ( dsim ) {
		if ( enable_profiling ) {
			auto start_time = std::chrono::high_resolution_clock::now();
			simulation_step( pVector, forces, constraints, dt , current_integrator);
			auto end_time = std::chrono::high_resolution_clock::now();
			auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time).count();
			accumulated_time_us += duration;
			profiling_step_count++;
			
			if (profiling_step_count >= PROFILING_INTERVAL) {
				double avg_time_ms = (accumulated_time_us / 1000.0) / PROFILING_INTERVAL;
				const char* integrator_names[] = {"Euler", "Mid-point", "RK4", "Implicit"};
				
				printf("[Performance] %s Integrator | Avg step time: %.5f ms\n", 
					integrator_names[current_integrator], avg_time_ms);
				
				accumulated_time_us = 0;
				profiling_step_count = 0;
			}
		} else {
            simulation_step( pVector, forces, constraints, dt , current_integrator);
        }
    }
    else {
        get_from_UI();
        remap_GUI();
    }

    glutSetWindow ( win_id );
    glutPostRedisplay ();
}

static void display_func ( void )
{
	pre_display ();

	draw_forces();
	draw_constraints();
	draw_particles();

	post_display ();
}


/*
----------------------------------------------------------------------
open_glut_window --- open a glut compatible window and set callbacks
----------------------------------------------------------------------
*/

static void open_glut_window ( void )
{
	glutInitDisplayMode ( GLUT_RGBA | GLUT_DOUBLE );

	glutInitWindowPosition ( 0, 0 );
	glutInitWindowSize ( win_x, win_y );
	win_id = glutCreateWindow ( "Particletoys!" );

	glClearColor ( 0.0f, 0.0f, 0.0f, 1.0f );
	glClear ( GL_COLOR_BUFFER_BIT );
	glutSwapBuffers ();
	glClear ( GL_COLOR_BUFFER_BIT );
	glutSwapBuffers ();

	glEnable(GL_LINE_SMOOTH);
	glEnable(GL_POLYGON_SMOOTH);

	pre_display ();

	glutKeyboardFunc ( key_func );
	glutMouseFunc ( mouse_func );
	glutMotionFunc ( motion_func );
	glutReshapeFunc ( reshape_func );
	glutIdleFunc ( idle_func );
	glutDisplayFunc ( display_func );
}


/*
----------------------------------------------------------------------
main --- main routine
----------------------------------------------------------------------
*/

int main ( int argc, char ** argv )
{
	printf ( "\t Switch scenes with 1 (rod), 2 (cloth), 3 (hair)\n" );
	printf ( "\t Switch integrator: 'e' Euler, 'm' Mid-point, 'r' RK4, 'i' Implicit\n" );
	printf("\t Press 'v' to toggle Rod Constraint Formulation (Scene 1)\n");
	printf ( "\t Change time step with '+' and '-', (hold shift for small steps)\n" );
	printf ( "\t Toggle performance profiling with 'p'\n" );
	glutInit ( &argc, argv );

	if ( argc == 1 ) {
		N = 64;
		dt = 0.1f;
		d = 5.f;
		fprintf ( stderr, "Using defaults : N=%d dt=%g d=%g\n",
			N, dt, d );
	} else {
		N = atoi(argv[1]);
		dt = atof(argv[2]);
		d = atof(argv[3]);
	}

	printf ( "\n\nHow to use this application:\n\n" );
	printf ( "\t Toggle construction/simulation display with the spacebar key\n" );
	printf ( "\t Dump frames by pressing the 'd' key\n" );
	printf ( "\t Quit by pressing the 'q' key\n" );

	dsim = 0;
	dump_frames = 0;
	frame_number = 0;
	
	init_system();
	
	win_x = 512;
	win_y = 512;
	open_glut_window ();

	glutMainLoop ();

	exit ( 0 );
}

