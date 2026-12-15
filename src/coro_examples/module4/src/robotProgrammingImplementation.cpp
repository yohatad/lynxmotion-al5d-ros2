/*******************************************************************************************************************
 *   Task-level robot programming for a LynxMotion AL5D robot arm
 *   --------------------------------------------------------------------
 *
 *   Implementation file
 *
 *   Audit Trail
 *   -----------
 *   11 February 2022: factored out the Lynxmotion utility functions into a separate file (lynxmotionUtilities.cpp)
 *
 *
 *******************************************************************************************************************/

#include <module4/robotProgramming.h>
#include <module4/lynxmotionUtilities.h>

/*=======================================================*/
/* Utility functions                                     */ 
/*=======================================================*/

/* ROS has to be shut down before exit(): otherwise the program crashes while it ends */

static void shutdown_and_exit(int status) {
   ros_node.reset();
   rclcpp::shutdown();
   exit(status);
}

void display_error_and_exit(const char *error_message) {
   printf("%s\n", error_message);
   printf("Hit any key to continue >>");
   getchar();
   shutdown_and_exit(1);
}

void prompt_and_exit(int status) {
   printf("Press any key to continue and close terminal ... \n");
   getchar();
   shutdown_and_exit(status);
}

void prompt_and_continue() {
   printf("Press any key to continue ... \n");
   getchar();
}

void wait(int ms)
{
   usleep(ms * 1000);
}

void print_message_to_file(FILE *fp, char message[]) {
   fprintf(fp,"The message is: %s\n", message);
}

void fail(char *message) {
    printf("%s\n", message);
    printf("Enter any character to finish >>");
    getchar();
    exit(1);
}


/*=======================================================*/
/* Other functions                                     */ 
/*=======================================================*/

/* if you add functionality to the application, put the relevant functions here */
/* and don't forget to declare them in the interface file, robotProgramming.h   */
