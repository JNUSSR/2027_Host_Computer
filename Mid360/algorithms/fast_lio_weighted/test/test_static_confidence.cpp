#include "static_confidence.h"

#include <iostream>
#include <stdexcept>

void require(bool condition, const char *message)
{
    if (!condition) throw std::runtime_error(message);
}

int main()
{
    try
    {
        StaticConfidence reference(0.5, 0.6, 5);
        require(!reference.ready(), "empty reference must not be ready");
        require(reference.trusted_cells() == 0, "empty reference has no trusted cells");
        for (int frame = 0; frame < 5; ++frame)
        {
            reference.begin_frame();
            for (int duplicate = 0; duplicate < 100; ++duplicate)
                reference.observe(0.1, 0.1, 0.1);
            if (frame < 3) reference.observe(-0.1, 0.1, 0.1);
            if (frame == 0)
            {
                for (int duplicate = 0; duplicate < 100; ++duplicate)
                    reference.observe(1.1, 0.1, 0.1);
            }
            reference.observe(std::numeric_limits<double>::infinity(), 0, 0);
            reference.observe(0, std::numeric_limits<double>::quiet_NaN(), 0);
            reference.observe(0, 0, 1e20);
            reference.end_frame();
            if (frame < 4)
                require(!reference.trusted(0.1, 0.1, 0.1), "minimum frame gate");
        }
        require(reference.ready(), "reference should be ready after five frames");
        require(reference.frames() == 5, "one count per completed frame");
        require(reference.cells() == 3, "invalid coordinates must be ignored");
        require(reference.trusted_cells() == 2, "inclusive fraction threshold");
        require(reference.trusted(-0.1, 0.1, 0.1), "negative coordinates use floor");
        require(!reference.trusted(-0.6, 0.1, 0.1), "negative voxels stay separate");
        require(!reference.trusted(1.1, 0.1, 0.1), "duplicate points count once per frame");
        require(!reference.trusted(10.0, 0.1, 0.1), "unknown cells are untrusted");
        require(!reference.trusted(1e20, 0, 0), "out-of-range queries are untrusted");
        std::cout << "StaticConfidence checks passed\n";
    }
    catch (const std::exception &error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
