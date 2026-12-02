#include <iostream>
#include <string>
#include <apriltag/apriltag.h>
#include <apriltag/tag36h11.h>
#include <apriltag/common/image_u8.h>

int main()
{
    apriltag_family_t *family = tag36h11_create();

    if (!family) {
        std::cerr << "Failed to create tag36h11 family\n";
        return 1;
    }

    std::cout << "Available tag36h11 IDs: "
              << family->ncodes << std::endl;

    for (int id = 0; id < 4; id++) {

        if (id >= static_cast<int>(family->ncodes)) {
            std::cerr << "Invalid tag ID: " << id << std::endl;
            tag36h11_destroy(family);
            return 1;
        }

        image_u8_t *image = apriltag_to_image(family, id);

        if (!image) {
            std::cerr << "Failed to generate tag " << id << std::endl;
            tag36h11_destroy(family);
            return 1;
        }

        std::string filename =
            "/home/bzo850/catkin_ws/src/hw3_apriltag/markers/tag_" +
            std::to_string(id) + ".pgm";

        int result = image_u8_write_pnm(image, filename.c_str());

        std::cout << "Generated tag ID " << id
                  << ": " << filename
                  << " (" << image->width << "x"
                  << image->height << ")" << std::endl;

        image_u8_destroy(image);

        if (result != 0) {
            std::cerr << "Failed to save tag " << id << std::endl;
            tag36h11_destroy(family);
            return 1;
        }
    }

    tag36h11_destroy(family);

    return 0;
}
