int singleMain(int, const char *const *);
int atlasMain(int, const char *const *);
int main(int argc, char **argv) {
    return argc > 1 && argv[1][0] == '@' ? atlasMain(argc-1, argv+1) : singleMain(argc, argv);
}
