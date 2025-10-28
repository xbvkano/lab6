# Questions

1. Why do we need to rebuild our C++ files between changes? (Hint: Mention CMakeLists.txt)
   Cpp files are converted into binaries, when we change the code we need to re compile it using the setting on CMakeList.txt
2. What does --symlink-install do?
   It makes the install space contain symlinks back to the build outputs instead of copying files. You still need to rebuild after code changes, but install time is faster and you avoid copying big trees each build.
3. What happens when you change the number\_iter within *transform.cpp*? (Mention: convergence)

&nbsp;   It sets how many optimization iterations will be done, if we have too small of a number the algorithm may not converge therefore stopping early and making poor alignments, however making the number too big can be very time consuming without great return, the best thing is finding middle ground where it is reasonably fast and good enough

