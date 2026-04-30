// ParticleToy.cpp : GLUT demo for Project 1 particle systems.

#include "AngularSpringForce.h"
#include "CircularWireConstraint.h"
#include "GravityForce.h"
#include "HorizontalForce.h"
#include "HorizontalLineConstraint.h"
#include "MouseSpringForce.h"
#include "Particle.h"
#include "PinConstraint.h"
#include "RodConstraint.h"
#include "Solver.h"
#include "SpringForce.h"
#include "imageio.h"

#include <GL/glut.h>
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <vector>

enum SceneMode {
	SCENE_CONSTRAINTS = 1,
	SCENE_CLOTH = 2,
	SCENE_HAIR = 3
};

static float dt;
static int dsim;
static int dump_frames;
static int frame_number;

static std::vector<Particle*> pVector;
static std::vector<Force*> fVector;
static std::vector<Constraint*> cVector;
static std::vector<SpringForce*> springVector;
static std::vector<AngularSpringForce*> angularVector;
static std::vector<RodConstraint*> rodVector;

static GravityForce *gravityForce = 0;
static HorizontalForce *windForce = 0;
static MouseSpringForce *mouseForce = 0;

static SceneMode sceneMode = SCENE_CLOTH;
static IntegratorType integrator = INTEGRATOR_RK4;

static bool enableGravity = true;
static bool enableSprings = true;
static bool enableConstraints = true;
static bool enableMouse = true;
static bool enableWind = false;
static bool enableWall = false;
static bool enableAngular = true;
static bool enableHairCollision = true;
static bool useRodSqrtForm = false;
static bool drawVelocities = false;

static int win_id;
static int win_x, win_y;

static const Vec2f hairCollisionCenter(-0.10f, 0.05f);
static const float hairCollisionRadius = 0.18f;
static const float clothWallX = 0.78f;

static void apply_feature_toggles();

static Particle *add_particle(const Vec2f & position, float mass = 1.0f)
{
	Particle *p = new Particle(position, mass);
	pVector.push_back(p);
	return p;
}

static SpringForce *add_spring(Particle *a, Particle *b,
                               double restLength, double ks, double kd)
{
	SpringForce *spring = new SpringForce(a, b, restLength, ks, kd);
	fVector.push_back(spring);
	springVector.push_back(spring);
	return spring;
}

static void add_force(Force *force)
{
	fVector.push_back(force);
}

static void add_constraint(Constraint *constraint)
{
	cVector.push_back(constraint);
}

static Vec2f screen_to_world(int x, int y)
{
	return Vec2f(2.0f * x / (float)win_x - 1.0f,
	             1.0f - 2.0f * y / (float)win_y);
}

static Particle *nearest_particle(const Vec2f & position)
{
	Particle *best = 0;
	double bestDistance = 0.18 * 0.18;
	for (int i = 0; i < pVector.size(); ++i) {
		Vec2f delta = pVector[i]->m_Position - position;
		double distance = delta * delta;
		if (distance < bestDistance) {
			bestDistance = distance;
			best = pVector[i];
		}
	}
	return best;
}

/*
----------------------------------------------------------------------
free/clear/allocate simulation data
----------------------------------------------------------------------
*/

static void free_data(void)
{
	for (int i = 0; i < fVector.size(); ++i) {
		delete fVector[i];
	}
	for (int i = 0; i < cVector.size(); ++i) {
		delete cVector[i];
	}
	for (int i = 0; i < pVector.size(); ++i) {
		delete pVector[i];
	}

	fVector.clear();
	cVector.clear();
	pVector.clear();
	springVector.clear();
	angularVector.clear();
	rodVector.clear();
	gravityForce = 0;
	windForce = 0;
	mouseForce = 0;
}

static void clear_data(void)
{
	for (int ii = 0; ii < pVector.size(); ii++) {
		pVector[ii]->reset();
	}
	if (mouseForce) {
		mouseForce->clearParticle();
	}
}

static void create_constraint_scene(void)
{
	const Vec2f wireCenter(-0.35f, 0.22f);
	const double wireRadius = 0.25;
	const double rodLength = 0.28;

	Particle *p0 = add_particle(wireCenter + Vec2f((float)wireRadius, 0.0f), 1.0f);
	Particle *p1 = add_particle(Vec2f(0.02f, 0.22f), 1.0f);
	Particle *p2 = add_particle(Vec2f(0.30f, 0.22f), 1.0f);
	Particle *p3 = add_particle(Vec2f(0.58f, 0.22f), 1.0f);

	gravityForce = new GravityForce(pVector, 1.3f);
	add_force(gravityForce);
	add_spring(p0, p1, 0.37, 28.0, 2.0);
	add_spring(p2, p3, 0.28, 18.0, 1.4);

	RodConstraint *rod = new RodConstraint(p1, p2, rodLength, useRodSqrtForm);
	rodVector.push_back(rod);
	add_constraint(rod);
	add_constraint(new CircularWireConstraint(p0, wireCenter, wireRadius));

	mouseForce = new MouseSpringForce(55.0, 5.0);
	add_force(mouseForce);
}

static Particle *cloth_particle(std::vector<Particle*> & grid, int cols, int x, int y)
{
	return grid[y * cols + x];
}

static void create_cloth_scene(void)
{
	const int cols = 14;
	const int rows = 10;
	const float spacing = 0.085f;
	const float startX = -0.56f;
	const float startY = 0.68f;
	std::vector<Particle*> grid(cols * rows);

	for (int y = 0; y < rows; ++y) {
		for (int x = 0; x < cols; ++x) {
			Vec2f position(startX + x * spacing, startY - y * spacing);
			grid[y * cols + x] = add_particle(position, 0.18f);
		}
	}

	gravityForce = new GravityForce(pVector, 1.9f);
	add_force(gravityForce);
	windForce = new HorizontalForce(pVector, 1.65f);
	add_force(windForce);

	for (int y = 0; y < rows; ++y) {
		for (int x = 0; x < cols; ++x) {
			Particle *p = cloth_particle(grid, cols, x, y);
			if (x + 1 < cols) {
				add_spring(p, cloth_particle(grid, cols, x + 1, y), spacing, 210.0, 2.3);
			}
			if (y + 1 < rows) {
				add_spring(p, cloth_particle(grid, cols, x, y + 1), spacing, 210.0, 2.3);
			}
			if (x + 1 < cols && y + 1 < rows) {
				add_spring(p, cloth_particle(grid, cols, x + 1, y + 1), spacing * sqrt(2.0), 135.0, 1.8);
			}
			if (x > 0 && y + 1 < rows) {
				add_spring(p, cloth_particle(grid, cols, x - 1, y + 1), spacing * sqrt(2.0), 135.0, 1.8);
			}
			if (x + 2 < cols) {
				add_spring(p, cloth_particle(grid, cols, x + 2, y), 2.0 * spacing, 70.0, 1.1);
			}
			if (y + 2 < rows) {
				add_spring(p, cloth_particle(grid, cols, x, y + 2), 2.0 * spacing, 70.0, 1.1);
			}
		}
	}

	const float lineMinX = startX - 0.12f;
	const float lineMaxX = startX + (cols - 1) * spacing + 0.12f;
	for (int x = 0; x < cols; ++x) {
		add_constraint(new HorizontalLineConstraint(cloth_particle(grid, cols, x, 0),
		                                            startY, lineMinX, lineMaxX));
	}
	add_constraint(new PinConstraint(cloth_particle(grid, cols, 0, 0),
	                                 cloth_particle(grid, cols, 0, 0)->m_ConstructPos));
	add_constraint(new PinConstraint(cloth_particle(grid, cols, cols - 1, 0),
	                                 cloth_particle(grid, cols, cols - 1, 0)->m_ConstructPos));

	mouseForce = new MouseSpringForce(75.0, 5.5);
	add_force(mouseForce);
}

static void create_hair_scene(void)
{
	const int count = 14;
	const float spacing = 0.075f;
	const Vec2f root(-0.38f, 0.70f);
	std::vector<Particle*> strand(count);

	for (int i = 0; i < count; ++i) {
		float bend = 0.018f * sinf(0.55f * i);
		strand[i] = add_particle(root + Vec2f(bend, -i * spacing), 0.12f);
	}

	gravityForce = new GravityForce(pVector, 1.7f);
	add_force(gravityForce);
	for (int i = 0; i + 1 < count; ++i) {
		add_spring(strand[i], strand[i + 1], spacing, 140.0, 2.0);
	}
	for (int i = 0; i + 2 < count; ++i) {
		AngularSpringForce *angular =
			new AngularSpringForce(strand[i], strand[i + 1], strand[i + 2],
			                       M_PI, 1.35, 0.10);
		angularVector.push_back(angular);
		add_force(angular);
	}

	add_constraint(new PinConstraint(strand[0], strand[0]->m_ConstructPos));

	mouseForce = new MouseSpringForce(45.0, 4.0);
	add_force(mouseForce);
}

static void init_system(void)
{
	free_data();

	switch (sceneMode) {
	case SCENE_CONSTRAINTS:
		create_constraint_scene();
		break;
	case SCENE_CLOTH:
		create_cloth_scene();
		break;
	case SCENE_HAIR:
		create_hair_scene();
		break;
	}

	clear_data();
	apply_feature_toggles();
}

static void apply_feature_toggles()
{
	if (gravityForce) {
		gravityForce->setEnabled(enableGravity);
	}
	if (windForce) {
		windForce->setEnabled(enableWind && sceneMode == SCENE_CLOTH);
	}
	if (mouseForce) {
		mouseForce->setEnabled(enableMouse);
		if (!enableMouse) {
			mouseForce->clearParticle();
		}
	}
	for (int i = 0; i < springVector.size(); ++i) {
		springVector[i]->setEnabled(enableSprings);
	}
	for (int i = 0; i < angularVector.size(); ++i) {
		angularVector[i]->setEnabled(enableAngular);
	}
	for (int i = 0; i < cVector.size(); ++i) {
		cVector[i]->setEnabled(enableConstraints);
	}
	for (int i = 0; i < rodVector.size(); ++i) {
		rodVector[i]->setUseSqrtForm(useRodSqrtForm);
	}
}

/*
----------------------------------------------------------------------
OpenGL specific drawing routines
----------------------------------------------------------------------
*/

static void pre_display(void)
{
	glViewport(0, 0, win_x, win_y);
	glMatrixMode(GL_PROJECTION);
	glLoadIdentity();
	gluOrtho2D(-1.0, 1.0, -1.0, 1.0);
	glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
	glClear(GL_COLOR_BUFFER_BIT);
}

static void post_display(void)
{
	if (dump_frames) {
		const int FRAME_INTERVAL = 4;
		if ((frame_number % FRAME_INTERVAL) == 0) {
			const unsigned int w = glutGet(GLUT_WINDOW_WIDTH);
			const unsigned int h = glutGet(GLUT_WINDOW_HEIGHT);
			unsigned char *buffer = (unsigned char *) malloc(w * h * 4 * sizeof(unsigned char));
			if (!buffer) {
				exit(-1);
			}
			glReadPixels(0, 0, w, h, GL_RGBA, GL_UNSIGNED_BYTE, buffer);
			static char filename[80];
			sprintf(filename, "snapshots/img%.5i.png", frame_number / FRAME_INTERVAL);
			printf("Dumped %s.\n", filename);
			saveImageRGBA(filename, buffer, w, h);
			free(buffer);
		}
	}
	frame_number++;

	glutSwapBuffers();
}

static void draw_circle(const Vec2f & center, float radius)
{
	glBegin(GL_LINE_LOOP);
	for (int i = 0; i < 48; ++i) {
		float angle = (float)(2.0 * M_PI * i / 48.0);
		glVertex2f(center[0] + cosf(angle) * radius,
		           center[1] + sinf(angle) * radius);
	}
	glEnd();
}

static void draw_colliders(void)
{
	if (sceneMode == SCENE_CLOTH && enableWall) {
		glBegin(GL_LINES);
		glColor3f(1.0f, 0.2f, 0.2f);
		glVertex2f(clothWallX, -1.0f);
		glVertex2f(clothWallX, 1.0f);
		glEnd();
	}

	if (sceneMode == SCENE_HAIR && enableHairCollision) {
		glColor3f(0.75f, 0.45f, 1.0f);
		draw_circle(hairCollisionCenter, hairCollisionRadius);
	}
}

static void draw_particles(void)
{
	for (int ii = 0; ii < pVector.size(); ii++) {
		pVector[ii]->draw();
	}
}

static void draw_forces(void)
{
	for (int ii = 0; ii < fVector.size(); ii++) {
		if (fVector[ii]->isEnabled()) {
			fVector[ii]->draw();
		}
	}
}

static void draw_constraints(void)
{
	for (int ii = 0; ii < cVector.size(); ii++) {
		if (cVector[ii]->isEnabled()) {
			cVector[ii]->draw();
		}
	}
}

static void draw_velocity_vectors(void)
{
	if (!drawVelocities) {
		return;
	}

	glBegin(GL_LINES);
	glColor3f(0.25f, 1.0f, 0.35f);
	for (int i = 0; i < pVector.size(); ++i) {
		Vec2f p = pVector[i]->m_Position;
		Vec2f q = p + 0.08f * pVector[i]->m_Velocity;
		glVertex2f(p[0], p[1]);
		glVertex2f(q[0], q[1]);
	}
	glEnd();
}

/*
----------------------------------------------------------------------
GLUT callback routines
----------------------------------------------------------------------
*/

static void print_status(void)
{
	const char *sceneName =
		sceneMode == SCENE_CONSTRAINTS ? "constraints" :
		sceneMode == SCENE_CLOTH ? "cloth" : "hair";

	printf("Scene=%s  integrator=%s  dt=%.5f  gravity=%d springs=%d constraints=%d mouse=%d wind=%d wall=%d angular=%d hairCollision=%d rod=%s\n",
	       sceneName, integrator_name(integrator), dt,
	       enableGravity ? 1 : 0,
	       enableSprings ? 1 : 0,
	       enableConstraints ? 1 : 0,
	       enableMouse ? 1 : 0,
	       enableWind ? 1 : 0,
	       enableWall ? 1 : 0,
	       enableAngular ? 1 : 0,
	       enableHairCollision ? 1 : 0,
	       useRodSqrtForm ? "sqrt" : "squared");
}

static void print_controls(void)
{
	printf("\nProject 1 particle system controls:\n\n");
	printf("  space pause/run, c reset, d dump frames, q quit\n");
	printf("  1 constraint demo, 2 cloth, 3 hair\n");
	printf("  e Euler, m midpoint, r RK4, i implicit CG\n");
	printf("  g gravity, s springs, x constraints, u mouse spring\n");
	printf("  w horizontal cloth force, l cloth wall, a angular springs, h hair collision\n");
	printf("  f rod squared/sqrt form, v velocity visualization, +/- timestep\n\n");
	print_status();
}

static void key_func(unsigned char key, int x, int y)
{
	switch (key) {
	case 'c':
	case 'C':
		clear_data();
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

	case ' ':
		dsim = !dsim;
		break;

	case '1':
		sceneMode = SCENE_CONSTRAINTS;
		init_system();
		break;
	case '2':
		sceneMode = SCENE_CLOTH;
		init_system();
		break;
	case '3':
		sceneMode = SCENE_HAIR;
		init_system();
		break;

	case 'e':
	case 'E':
		integrator = INTEGRATOR_EULER;
		break;
	case 'm':
	case 'M':
		integrator = INTEGRATOR_MIDPOINT;
		break;
	case 'r':
	case 'R':
		integrator = INTEGRATOR_RK4;
		break;
	case 'i':
	case 'I':
		integrator = INTEGRATOR_IMPLICIT;
		break;

	case 'g':
	case 'G':
		enableGravity = !enableGravity;
		break;
	case 's':
	case 'S':
		enableSprings = !enableSprings;
		break;
	case 'x':
	case 'X':
		enableConstraints = !enableConstraints;
		break;
	case 'u':
	case 'U':
		enableMouse = !enableMouse;
		break;
	case 'w':
	case 'W':
		enableWind = !enableWind;
		break;
	case 'l':
	case 'L':
		enableWall = !enableWall;
		break;
	case 'a':
	case 'A':
		enableAngular = !enableAngular;
		break;
	case 'h':
	case 'H':
		enableHairCollision = !enableHairCollision;
		break;
	case 'f':
	case 'F':
		useRodSqrtForm = !useRodSqrtForm;
		break;
	case 'v':
	case 'V':
		drawVelocities = !drawVelocities;
		break;
	case '+':
	case '=':
		dt *= 1.25f;
		break;
	case '-':
	case '_':
		dt /= 1.25f;
		break;
	default:
		return;
	}

	apply_feature_toggles();
	print_status();
}

static void mouse_func(int button, int state, int x, int y)
{
	if (button != GLUT_LEFT_BUTTON || !mouseForce || !enableMouse) {
		return;
	}

	Vec2f mousePosition = screen_to_world(x, y);
	mouseForce->setMousePosition(mousePosition);

	if (state == GLUT_DOWN) {
		mouseForce->setParticle(nearest_particle(mousePosition));
	} else if (state == GLUT_UP) {
		mouseForce->clearParticle();
	}
}

static void motion_func(int x, int y)
{
	if (mouseForce) {
		mouseForce->setMousePosition(screen_to_world(x, y));
	}
}

static void reshape_func(int width, int height)
{
	win_x = width;
	win_y = height > 0 ? height : 1;
}

static CollisionSettings current_collision_settings(void)
{
	CollisionSettings collisions;
	if (sceneMode == SCENE_CLOTH && enableWall) {
		collisions.enableVerticalWall = true;
		collisions.verticalWallX = clothWallX;
		collisions.wallRestitution = 0.30f;
	}
	if (sceneMode == SCENE_HAIR && enableHairCollision) {
		collisions.enableCircle = true;
		collisions.circleCenter = hairCollisionCenter;
		collisions.circleRadius = hairCollisionRadius;
		collisions.circleRestitution = 0.20f;
	}
	return collisions;
}

static void idle_func(void)
{
	if (dsim) {
		simulation_step(pVector, fVector, cVector, springVector, dt,
		                integrator, enableConstraints,
		                current_collision_settings());
	}

	glutSetWindow(win_id);
	glutPostRedisplay();
}

static void display_func(void)
{
	pre_display();

	draw_colliders();
	draw_forces();
	draw_constraints();
	draw_velocity_vectors();
	draw_particles();

	post_display();
}

/*
----------------------------------------------------------------------
open_glut_window --- open a glut compatible window and set callbacks
----------------------------------------------------------------------
*/

static void open_glut_window(void)
{
	glutInitDisplayMode(GLUT_RGBA | GLUT_DOUBLE);

	glutInitWindowPosition(0, 0);
	glutInitWindowSize(win_x, win_y);
	win_id = glutCreateWindow("Project 1: Particle Systems");

	glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
	glClear(GL_COLOR_BUFFER_BIT);
	glutSwapBuffers();
	glClear(GL_COLOR_BUFFER_BIT);
	glutSwapBuffers();

	glEnable(GL_LINE_SMOOTH);
	glEnable(GL_POLYGON_SMOOTH);
	glLineWidth(1.5f);

	pre_display();

	glutKeyboardFunc(key_func);
	glutMouseFunc(mouse_func);
	glutMotionFunc(motion_func);
	glutPassiveMotionFunc(motion_func);
	glutReshapeFunc(reshape_func);
	glutIdleFunc(idle_func);
	glutDisplayFunc(display_func);
}

/*
----------------------------------------------------------------------
main --- main routine
----------------------------------------------------------------------
*/

int main(int argc, char **argv)
{
	glutInit(&argc, argv);

	if (argc >= 3) {
		dt = (float) atof(argv[2]);
	} else if (argc >= 2) {
		dt = (float) atof(argv[1]);
	} else {
		dt = 0.006f;
	}

	dsim = 1;
	dump_frames = 0;
	frame_number = 0;

	win_x = 720;
	win_y = 720;

	init_system();
	print_controls();
	open_glut_window();

	glutMainLoop();

	exit(0);
}
