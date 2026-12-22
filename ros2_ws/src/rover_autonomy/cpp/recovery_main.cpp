namespace rover_autonomy::recovery {
int run_selector(int argc, char ** argv, bool backup);
}

int main(int argc, char ** argv)
{
#ifdef ROVER_BACKUP_SELECTOR
  constexpr bool backup = true;
#else
  constexpr bool backup = false;
#endif
  return rover_autonomy::recovery::run_selector(argc, argv, backup);
}
